"""Exercise real preprocessing and rotated NMS without loading model weights."""
from types import SimpleNamespace
import unittest
import numpy as np
from rbnx_object_detect_for_arm.yolo_onnx import OnnxObb

class Session:
    def __init__(self,output):self.output=output
    def get_inputs(self):return [SimpleNamespace(name='images')]
    def run(self,_,inputs):self.tensor=inputs['images'];return [self.output]

class OnnxPostprocessTests(unittest.TestCase):
    def runner(self,rows):
        r=object.__new__(OnnxObb);r.imgsz=320;r.iou=.45;r.names={0:'a',1:'b'}
        r.session=Session(np.asarray(rows,dtype=np.float32).T[None]);return r
    def test_letterbox_coordinates_rgb_and_per_class_rotated_nms(self):
        r=self.runner([[160,160,64,32,.9,.1,0],[160,160,64,32,.8,.1,0],[160,160,64,32,.1,.85,0]])
        image=np.full((100,200,3),[10,20,30],dtype=np.uint8)
        result=r.predict(image,.5)
        self.assertEqual([x['label'] for x in result],['a','b'])
        for box in result:
            corners=np.asarray(box['top_corners_px'])
            np.testing.assert_allclose(corners.min(axis=0),[80,40],atol=1e-5)
            np.testing.assert_allclose(corners.max(axis=0),[120,60],atol=1e-5)
        self.assertEqual(r.session.tensor.shape,(1,3,320,320))
        self.assertEqual(r.session.tensor.dtype,np.float32)
        np.testing.assert_allclose(r.session.tensor[0,:,80,0],np.array([30,20,10])/255,atol=1e-7)
    def test_low_scores_return_no_candidates(self):
        self.assertEqual(self.runner([[160,160,64,32,.1,.2,0]]).predict(np.zeros((100,200,3),np.uint8),.5),[])
    def test_unknown_export_shape_is_not_guessed(self):
        r=self.runner([[160,160,64,32,.9,.1,0]]);r.session.output=np.zeros((1,6,2),np.float32)
        with self.assertRaisesRegex(ValueError,'output layout'):r.predict(np.zeros((100,200,3),np.uint8),.5)

if __name__=='__main__':unittest.main()
