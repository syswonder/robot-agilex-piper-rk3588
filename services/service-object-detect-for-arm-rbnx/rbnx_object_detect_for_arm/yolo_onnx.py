"""Optional CPU ONNX runner for Ultralytics raw OBB exports; no robot dependencies."""
import ast
import cv2
import numpy as np


class OnnxObb:
    def __init__(self, weights, imgsz, iou, threads=4):
        try:
            import onnxruntime as ort
        except ImportError as error:
            raise ValueError('Install requirements-yolo-onnx.txt for ONNX weights') from error
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        opts.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(weights), sess_options=opts, providers=['CPUExecutionProvider'])
        meta = self.session.get_modelmeta().custom_metadata_map
        if meta.get('task') != 'obb' or meta.get('end2end', 'False').lower() == 'true':
            raise ValueError('Unsupported ONNX export: require raw Ultralytics OBB without end-to-end NMS')
        self.names = ast.literal_eval(meta['names'])
        if not isinstance(self.names, dict) or set(self.names) != set(range(len(self.names))):
            raise ValueError('ONNX class names must be a contiguous integer-keyed mapping')
        self.imgsz, self.iou = imgsz, iou
        if self.session.get_inputs()[0].type != 'tensor(float)':
            raise ValueError('ONNX runner requires float32 input')
        shape = self.session.get_inputs()[0].shape
        if len(shape) != 4 or any(isinstance(v, int) and v != imgsz for v in shape[2:]):
            raise ValueError('yolo_imgsz differs from fixed ONNX input dimensions')

    def predict(self, image, confidence):
        h, w = image.shape[:2]
        r = min(self.imgsz / w, self.imgsz / h)
        rw, rh = round(w * r), round(h * r)
        left, top = round((self.imgsz-rw)/2-.1), round((self.imgsz-rh)/2-.1)
        padded = cv2.copyMakeBorder(cv2.resize(image, (rw, rh)), top, self.imgsz-rh-top,
                                   left, self.imgsz-rw-left, cv2.BORDER_CONSTANT, value=(114,114,114))
        tensor = np.ascontiguousarray(padded[:,:,::-1].transpose(2,0,1)[None], dtype=np.float32) / 255
        output = self.session.run(None, {self.session.get_inputs()[0].name: tensor})[0]
        nc = len(self.names)
        if output.ndim != 3 or output.shape[0] != 1 or output.shape[1] != 5+nc:
            raise ValueError('Unsupported ONNX OBB output layout')
        rows = output[0].T
        scores = rows[:,4:4+nc]
        ids = scores.argmax(axis=1)
        conf = scores[np.arange(len(rows)),ids]
        keep = conf >= confidence
        rows, ids, conf = rows[keep], ids[keep], conf[keep]
        found = []
        for cls in sorted(set(ids.tolist())):
            indices = np.where(ids == cls)[0]
            rects = [(((float(rows[i,0])-left)/r, (float(rows[i,1])-top)/r),
                      (float(rows[i,2])/r,float(rows[i,3])/r),float(np.degrees(rows[i,-1]))) for i in indices]
            retained = cv2.dnn.NMSBoxesRotated(rects, conf[indices].astype(float).tolist(), confidence, self.iou)
            for local in np.asarray(retained).reshape(-1):
                found.append(dict(label=self.names[cls],confidence=float(conf[indices[local]]),
                                  grasp_geometry='flat_top',top_corners_px=cv2.boxPoints(rects[local]).tolist()))
        return found
