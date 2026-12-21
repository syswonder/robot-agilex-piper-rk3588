# SPDX-License-Identifier: MulanPSL-2.0
"""Conservative pixel geometry for explicitly configured tabletop fixtures.

VLM confirms identity. This module grounds the configured fixture in actual
pixels; ambiguous/absent masks never yield a motion target. No robot access.
"""
import re
import cv2
import numpy as np


def described_object(payload):
    for message in payload.get('messages', []):
        content = message.get('content', [])
        if not isinstance(content, list):
            continue
        for item in content:
            if item.get('type') != 'text':
                continue
            text = item.get('text', '')
            # Only refine localization requests, never hold-verification answers.
            match = re.search(r'Locate exactly one object matching this description: (.+?)\. ', text)
            if match:
                return match.group(1).strip("'\"").casefold()
    return ''


def select_profile(description, profiles):
    matches = [(name, p) for name, p in profiles.items()
               if any(alias.casefold() == description for alias in p['aliases'])]
    return matches[0] if len(matches) == 1 else None


def refine(image, detection, profile):
    if detection.get('found') is not True:
        return detection, {'status': 'vlm_not_found'}
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = np.zeros(image.shape[:2], np.uint8)
    for low, high in profile['hsv_ranges']:
        mask |= cv2.inRange(hsv, tuple(low), tuple(high))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    x0, y0, x1, y1 = profile['roi_px']
    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not profile['min_area_px'] <= area <= profile['max_area_px']:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        # Never crop a partial target into a new artificial grasp center.
        if x <= x0 or y <= y0 or x+w >= x1 or y+h >= y1:
            continue
        lengths = cv2.minAreaRect(contour)[1]
        if min(lengths) < 3 or max(lengths)/min(lengths) < profile['min_aspect_ratio']:
            continue
        candidates.append(contour)
    if len(candidates) != 1:
        return {'found': False, 'reason': 'PIXEL_GROUNDING_AMBIGUOUS: expected one configured color fixture'}, {'status': 'ambiguous', 'candidate_count': len(candidates)}
    contour = candidates[0]
    filled = np.zeros_like(mask)
    cv2.drawContours(filled, [contour], -1, 255, cv2.FILLED)
    ys, xs = np.nonzero(filled)
    pixels = np.column_stack((xs, ys)).astype(float)
    center = np.mean(pixels, axis=0)
    _, eigenvectors = np.linalg.eigh(np.cov(pixels.T))
    direction = eigenvectors[:, 0]  # Minor axis: opposing body edges.
    points = []
    for sign in (-1, 1):
        last = center.copy()
        for t in np.arange(0, 2*max(image.shape[:2]), .25):
            point = center + sign*t*direction
            xx, yy = np.rint(point).astype(int)
            if not (0 <= xx < mask.shape[1] and 0 <= yy < mask.shape[0]) or not filled[yy, xx]:
                break
            last = point
        points.append(last.tolist())
    width = np.linalg.norm(np.array(points[1])-points[0])
    if width < 5:
        return {'found': False, 'reason': 'PIXEL_GROUNDING_INVALID: body section too narrow'}, {'status': 'invalid_section'}
    # A semantic box very far from the measured object does not authorize moving
    # to an unrelated same-colored object elsewhere in the workcell.
    bbox = detection.get('bbox_xyxy', [])
    if len(bbox) != 4 or not np.isfinite(bbox).all():
        return {'found': False, 'reason': 'PIXEL_GROUNDING_INVALID: missing semantic box'}, {'status': 'invalid_bbox'}
    semantic_center = (np.array(bbox[:2])+bbox[2:])/2
    discrepancy = float(np.linalg.norm(semantic_center-center))
    if discrepancy > profile['max_center_disagreement_px']:
        return {'found': False, 'reason': 'PIXEL_GROUNDING_MISMATCH: semantic and measured targets disagree'}, {'status': 'mismatch', 'disagreement_px': discrepancy}
    x, y, w, h = cv2.boundingRect(contour)
    result = {**detection, 'grasp_geometry': 'side_pair', 'bbox_xyxy': [x, y, x+w-1, y+h-1], 'side_points_px': points}
    result.pop('top_corners_px', None)
    return result, dict(status='grounded', pixel_center=np.mean(points, axis=0).tolist(),
                        disagreement_px=discrepancy, body_width_px=float(width), area_px=float(cv2.contourArea(contour)))
