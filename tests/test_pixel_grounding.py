"""Pixel grounding safety tests: no network, CAN, gripper or arm access."""
import sys,json,tempfile,os
from pathlib import Path
from unittest import TestCase,main
from unittest.mock import patch,Mock
import cv2,numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from tools.pixel_grounding.pixel_grounding import refine,described_object,select_profile
with patch.dict(os.environ, {'PIPER_GROUNDING_CONFIG': str(ROOT/'config/manipulation/pixel_grounding.example.yaml')}):
    from tools.pixel_grounding import grounding_proxy as proxy
CONFIG=yaml.safe_load((ROOT/'config/manipulation/pixel_grounding.example.yaml').read_text())
PROFILE=CONFIG['profiles']['carrot']

class PixelTests(TestCase):
    def image(self,second=False):
        image=np.full((720,1280,3),110,np.uint8)
        cv2.ellipse(image,(600,450),(25,65),20,0,360,(30,20,230),-1)
        if second:cv2.ellipse(image,(800,450),(25,65),20,0,360,(30,20,230),-1)
        return image
    def detection(self):return dict(found=True,label='胡萝卜',confidence=.96,bbox_xyxy=[550,500,650,650],grasp_geometry='side_pair',side_points_px=[[560,580],[630,580]])
    def test_corrects_hallucinated_coordinates_using_pixels(self):
        result,evidence=refine(self.image(),self.detection(),PROFILE)
        self.assertTrue(result['found']);self.assertEqual(evidence['status'],'grounded')
        center=np.mean(result['side_points_px'],axis=0)
        self.assertLess(np.linalg.norm(center-[600,450]),2)
        self.assertLess(result['bbox_xyxy'][3],530)
    def test_ambiguous_and_missing_masks_are_never_targets(self):
        for image in [self.image(True),np.full((720,1280,3),110,np.uint8)]:
            result,evidence=refine(image,self.detection(),PROFILE)
            self.assertFalse(result['found']);self.assertNotIn('side_points_px',result)
    def test_vlm_must_confirm_identity(self):
        result,_=refine(self.image(),dict(found=False,reason='absent'),PROFILE)
        self.assertFalse(result['found'])
    def test_far_away_semantic_object_is_not_replaced_with_color_fixture(self):
        detection={**self.detection(),'bbox_xyxy':[10,20,100,180]}
        result,evidence=refine(self.image(),detection,PROFILE)
        self.assertFalse(result['found']);self.assertEqual(evidence['status'],'mismatch')
    def test_edge_crop_is_not_invented_as_a_grasp(self):
        profile={**PROFILE,'roi_px':[590,220,1050,715]}
        self.assertFalse(refine(self.image(),self.detection(),profile)[0]['found'])
    def test_profile_selection_is_explicit_and_verification_is_not_localization(self):
        request=dict(messages=[dict(content=[dict(type='text',text="Locate exactly one object matching this description: '胡萝卜'. The supplied RGB image is 1280 by 720 pixels.")])])
        self.assertEqual(select_profile(described_object(request),CONFIG['profiles'])[0],'carrot')
        self.assertIsNone(select_profile('方块',CONFIG['profiles']))
        self.assertEqual(described_object(dict(messages=[dict(content=[dict(type='text',text='Inspect whether the end effector is holding carrot.')])])), '')
    def test_small_pixel_noise_keeps_fixture_center_stable(self):
        centers = []
        rng = np.random.default_rng(17)
        for _ in range(3):
            image = np.clip(self.image().astype(int)+rng.integers(-2,3,self.image().shape),0,255).astype(np.uint8)
            result,evidence = refine(image,self.detection(),PROFILE)
            self.assertTrue(result['found'])
            centers.append(np.mean(result['side_points_px'],axis=0))
        self.assertLess(np.max(np.linalg.norm(np.array(centers)-centers[0],axis=1)),3)
    def test_gateway_preserves_identity_and_never_records_credentials(self):
        import base64
        _,encoded=cv2.imencode('.jpg',self.image())
        payload=dict(messages=[dict(content=[dict(type='text',text="Locate exactly one object matching this description: '胡萝卜'. The supplied RGB image is 1280 by 720 pixels."),dict(type='image_url',image_url=dict(url='data:image/jpeg;base64,'+base64.b64encode(encoded).decode()))])])
        body=dict(choices=[dict(message=dict(content=json.dumps(self.detection())))])
        response=Mock(status_code=200);response.json.return_value=body
        with tempfile.TemporaryDirectory() as directory,patch.dict(proxy.CONFIG,dict(audit_dir=directory)),patch.object(proxy.requests,'post',return_value=response):
            result=proxy.forward(payload,'Bearer secret-test-only')
            detection=json.loads(json.loads(result.body)['choices'][0]['message']['content'])
            self.assertTrue(detection['found']);self.assertLess(detection['bbox_xyxy'][3],530)
            logs=''.join(p.read_text() for p in Path(directory).glob('*.json'))
            self.assertNotIn('secret-test-only',logs)
            self.assertIn('raw_detection',logs)
    def test_gateway_rejects_wrong_calibrated_image_size(self):
        import base64
        _,encoded=cv2.imencode('.jpg',np.zeros((200,200,3),np.uint8))
        payload=dict(messages=[dict(content=[dict(type='image_url',image_url=dict(url='data:image/jpeg;base64,'+base64.b64encode(encoded).decode()))])])
        with self.assertRaises(ValueError):proxy.image_from_request(payload)

if __name__=='__main__':main()
