import unittest,numpy as np
from types import SimpleNamespace as S
from perception_stage2.rgbd_decode import decode_pair
class DecodeTest(unittest.TestCase):
 def data(self):
  h=S(frame_id='cam',stamp=S(sec=1,nanosec=2));rgb=S(width=2,height=1,step=8,encoding='rgb8',data=bytes([10,20,30,40,50,60,0,0]),header=h);depth=S(width=2,height=1,step=12,encoding='32FC1',data=np.array([1.,np.nan,0.],'<f4').tobytes(),header=h,is_bigendian=False);info=S(width=2,height=1,header=h,k=[100,0,1,0,100,0,0,0,1]);return rgb,depth,info
 def test_padding_color_and_nan(self):
  image,z,k=decode_pair(*self.data());self.assertEqual(image.tolist(),[[[30,20,10],[60,50,40]]]);self.assertEqual(z.shape,(1,2));self.assertTrue(np.isnan(z[0,1]))
 def test_big_endian_millimeters(self):
  r,d,i=self.data();d.encoding='16UC1';d.is_bigendian=True;d.step=4;d.data=np.array([1000,2000],'>u2').tobytes();np.testing.assert_allclose(decode_pair(r,d,i)[1],[[1.,2.]])
 def test_alignment_reject(self):
  r,d,i=self.data();d.width=1
  with self.assertRaises(ValueError):decode_pair(r,d,i)
if __name__=='__main__':unittest.main()
