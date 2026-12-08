import math
import unittest
from types import SimpleNamespace as NS
import numpy as np
from franka_quest.capture import DesktopFrame
from franka_quest.capture import desktop_packet


def head(q=(0,0,0,1),p=(0,0,0),tracked=True):
    return NS(is_valid=True,is_tracked=tracked,pose=NS(
        position=NS(x=p[0],y=p[1],z=p[2]),
        orientation=NS(x=q[0],y=q[1],z=q[2],w=q[3])))


def data(p=(0,0,0),grip=0):
    return dict(valid=True,position=list(p),quaternion_xyzw=[0,0,0,1],grip=grip,trigger=0.)


class DesktopTests(unittest.TestCase):
    def test_capture_accepts_direct_head_pose_and_inactive_head(self):
        from unittest.mock import patch
        snapshot=NS(grip_pose=NS(is_valid=True,pose=head().pose),
                    inputs=NS(squeeze_value=0.,trigger_value=0.))
        f=DesktopFrame()
        with patch('franka_quest.capture.time.monotonic',side_effect=[1.,1.6,1.7]):
            self.assertFalse(desktop_packet(snapshot,0,head(),f)['valid'])
            self.assertTrue(desktop_packet(snapshot,1,head(),f)['valid'])
            self.assertFalse(desktop_packet(snapshot,2,None,f)['valid'])

    def calibrate(self,f,h):
        self.assertFalse(f.apply(data(),h,1.)['valid'])
        self.assertTrue(f.apply(data(),h,1.6)['valid'])

    def test_facing_headset_forward_right_up(self):
        f=DesktopFrame(); h=head();self.calibrate(f,h)
        # User's forward +Z becomes canonical -Z, right -X becomes +X.
        np.testing.assert_allclose(f.apply(data((-.2,.1,.3)),h,1.7)['position'],[.2,.1,-.3],atol=1e-12)

    def test_arbitrary_stage_heading(self):
        f=DesktopFrame();h=head(q=(0,math.sqrt(.5),0,math.sqrt(.5)))
        self.calibrate(f,h)
        np.testing.assert_allclose(f.apply(data((.2,0,0)),h,1.7)['position'],[0,0,-.2],atol=1e-12)

    def test_head_motion_and_loss_require_release(self):
        f=DesktopFrame();h=head();self.calibrate(f,h)
        self.assertFalse(f.apply(data(grip=1),head(p=(.03,0,0)),1.7)['valid'])
        self.assertFalse(f.apply(data(grip=1),h,2.5)['valid'])
        self.assertFalse(f.apply(data(),h,2.6)['valid'])
        self.assertTrue(f.apply(data(),h,3.2)['valid'])
        self.assertFalse(f.apply(data(),head(tracked=False),3.3)['valid'])

    def test_invalid_controller_and_held_start(self):
        f=DesktopFrame();h=head()
        self.assertFalse(f.apply(data(grip=1),h,1.)['valid'])
        self.calibrate(f,h)
        self.assertFalse(f.apply(dict(data(),valid=False),h,2.)['valid'])
        self.assertIsNotNone(f.reference)
        self.assertTrue(f.apply(data(),h,2.01)['valid'])

    def test_controller_dropout_does_not_hide_head_motion(self):
        f=DesktopFrame();h=head();self.calibrate(f,h)
        self.assertFalse(f.apply(dict(data(),valid=False),head(p=(.04,0,0)),2.)['valid'])
        self.assertIsNone(f.reference)
        self.assertFalse(f.apply(data(),h,2.01)['valid'])

    def test_recovered_controller_regrips_without_recalibration_or_target_jump(self):
        import json
        from pathlib import Path
        from franka_quest.packets import Sample
        from franka_quest.mapping import DirectLogic
        config=json.loads((Path(__file__).resolve().parents[1]/'config/vr_direct.json').read_text())
        logic=DirectLogic(config); f=DesktopFrame(); h=head(); self.calibrate(f,h)
        seq=0
        feedback=dict(stamp=0,fault=False,pose=[.45,0,.4,1,0,0,0])
        def feed(t,d):
            nonlocal seq
            packet=f.apply(d,h,t)
            packet.update(version=1,sequence=seq,sent=t); seq+=1
            feedback['stamp']=t
            return logic.update(Sample.parse(packet),t,feedback)
        self.assertFalse(feed(1.7,data()))
        self.assertTrue(feed(1.71,data(grip=1)))
        self.assertFalse(feed(1.72,dict(data(grip=1),valid=False)))
        # Held on recovery must NOT automatically resume motion.
        self.assertFalse(feed(1.73,data(p=(.3,0,0),grip=1)))
        self.assertFalse(feed(1.74,data(p=(.3,0,0))))
        self.assertTrue(feed(1.75,data(p=(.3,0,0),grip=1)))
        np.testing.assert_allclose(logic.mapper.p,feedback['pose'][:3])
        self.assertTrue(feed(1.76,data(p=(.31,0,0),grip=1)))
        self.assertGreater(np.linalg.norm(logic.mapper.p-np.array(feedback['pose'][:3])),.005)

    def test_head_pointing_down_does_not_calibrate(self):
        f=DesktopFrame();h=head(q=(math.sqrt(.5),0,0,math.sqrt(.5)))
        self.assertFalse(f.apply(data(),h,1.)['valid'])
        self.assertFalse(f.apply(data(),h,1.6)['valid'])
