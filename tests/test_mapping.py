import json
from pathlib import Path
import unittest
from types import SimpleNamespace as NS

import numpy as np
from scipy.spatial.transform import Rotation

from franka_quest.capture import packet
from franka_quest.mapping import Mapper, DirectLogic
from franka_quest.packets import Sample, COMMAND, FEEDBACK, unpack_feedback


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((Path(__file__).resolve().parents[1] / "config/preview.json").read_text())
        self.m = Mapper(self.config)
        self.seq = 0

    def feed(self, t, grip=1, p=(0, 0, 0), q=(0, 0, 0, 1), valid=True, sent=None):
        self.seq += 1
        s = Sample.parse(dict(version=1, sequence=self.seq, sent=t if sent is None else sent,
                              valid=valid, position=p, quaternion_xyzw=q, grip=grip, trigger=0.5))
        return self.m.step(s, t)

    def engage(self):
        self.feed(1, grip=0)
        self.feed(1.01)

    def test_requires_release_on_start(self):
        self.assertEqual(self.feed(1)["status"], "waiting_for_release")

    def test_axis_mapping_and_speed(self):
        self.engage()
        initial = self.m.p.copy()
        self.feed(1.11, p=(0, 0, -0.1))
        np.testing.assert_allclose(self.m.p - initial, [0.005, 0, 0])

    def test_reclutch_has_no_jump(self):
        self.engage()
        self.feed(1.1, p=(0, 0, -0.1))
        self.feed(1.2, grip=0)
        before = self.m.p.copy()
        self.feed(1.3, p=(2, 2, 2))
        np.testing.assert_allclose(self.m.p, before)

    def test_rotation_mapping_and_rate_limit(self):
        self.engage()
        initial = self.m.r
        self.feed(1.11, q=Rotation.from_euler("y", 90, degrees=True).as_quat())
        delta = (self.m.r * initial.inv()).as_rotvec()
        np.testing.assert_allclose(delta, [0, 0, 0.03], atol=1e-10)

    def test_timeout_requires_release(self):
        self.engage()
        p = self.m.p.copy()
        self.assertEqual(self.feed(1.4, sent=1.1)["status"], "stale_input")
        self.assertEqual(self.feed(1.41)["status"], "waiting_for_release")
        np.testing.assert_allclose(self.m.p, p)

    def test_tracking_and_workspace_fail_closed(self):
        self.engage()
        self.assertEqual(self.feed(1.1, valid=False)["status"], "tracking_lost")
        self.feed(1.2, grip=0)
        self.feed(1.3)
        self.assertEqual(self.feed(1.4, p=(0, 0, -10))["status"], "workspace_limit")
        self.assertEqual(self.feed(1.5)["status"], "waiting_for_release")

    def test_duplicate_and_future_packet(self):
        self.engage()
        self.seq -= 1
        self.assertEqual(self.feed(1.1)["status"], "out_of_order")
        self.assertEqual(self.feed(1.2, sent=5)["status"], "stale_input")

    def test_missing_packet_and_loop_stall(self):
        self.engage()
        self.assertEqual(self.m.step(None, 1.1)["status"], "input_missing")
        self.feed(1.2, grip=0)
        self.feed(1.3)
        self.assertEqual(self.feed(2)["status"], "waiting_for_release")

    def test_invalid_numeric_input(self):
        for q in ([0, 0, 0, 0], [0, 0, float("nan"), 1]):
            with self.assertRaises(ValueError):
                self.feed(1, q=q)
        with self.assertRaises(ValueError):
            self.feed(1, p=(float("inf"), 0, 0))

    def test_invalid_configuration(self):
        self.config["xr_to_base"][0] = [0, 0, 1]
        with self.assertRaises(ValueError):
            Mapper(self.config)

    def test_capture_schema_adapter(self):
        snapshot = NS(grip_pose=NS(is_valid=True, pose=NS(
            position=NS(x=1, y=2, z=3), orientation=NS(x=0, y=0, z=0, w=1))),
            inputs=NS(squeeze_value=0.8, trigger_value=0.4))
        sample = Sample.parse(packet(snapshot, 1))
        self.assertTrue(sample.valid)
        np.testing.assert_allclose(sample.position, [1, 2, 3])
        self.assertFalse(Sample.parse(packet(None, 2)).valid)


class DirectTests(unittest.TestCase):
    def setUp(self):
        self.logic=DirectLogic(json.loads((Path(__file__).resolve().parents[1]/'config/vr_direct.json').read_text()))
        self.feedback=dict(stamp=1.,fault=False,pose=[.45,0,.4,1,0,0,0])
        self.seq=0
    def feed(self,t,grip,z=0,valid=True):
        s=Sample.parse(dict(version=1,sequence=self.seq,sent=t,valid=valid,position=[0,0,z],
                            quaternion_xyzw=[0,0,0,1],grip=grip,trigger=0))
        self.seq+=1;self.feedback['stamp']=t
        return self.logic.update(s,t,self.feedback)
    def test_full_pose_not_ten_ms_ramp(self):
        self.assertFalse(self.feed(1,0));self.assertTrue(self.feed(1.01,1))
        self.assertTrue(self.feed(1.02,1,-.03))
        np.testing.assert_allclose(self.logic.mapper.p,[.486,0,.4])
    def test_no_start_with_held_grip(self):
        self.assertFalse(self.feed(1,1,-.03))
        self.assertEqual(self.logic.mapper.status,'waiting_for_release')
    def test_default_translation_and_rotation_directions(self):
        from scipy.spatial.transform import Rotation
        self.feed(1,0);self.feed(1.01,1)
        rotation=Rotation.from_euler('y',.1)
        sample=Sample.parse(dict(version=1,sequence=self.seq,sent=1.02,valid=True,
            position=[.02,.01,-.03],quaternion_xyzw=rotation.as_quat().tolist(),
            grip=1,trigger=0))
        self.feedback['stamp']=1.02
        self.assertTrue(self.logic.update(sample,1.02,self.feedback))
        np.testing.assert_allclose(self.logic.mapper.p,[.486,-.024,.412])
        basis=self.logic.mapper.basis
        expected=Rotation.from_matrix(basis @ rotation.as_matrix() @ basis.T)*Rotation.from_quat([1,0,0,0])
        np.testing.assert_allclose(self.logic.mapper.r.as_matrix(),expected.as_matrix(),atol=1e-12)
    def test_all_rotation_directions_preserved_relative_to_clutch(self):
        from scipy.spatial.transform import Rotation
        from franka_quest.mapping import Mapper
        anchor=Rotation.from_euler('xyz',[.3,-.2,.5])
        for axis in ('x','y','z'):
            m=Mapper(self.logic.mapper.c)
            initial=m.r
            delta=Rotation.from_euler(axis,.1)
            for seq,(grip,rotation) in enumerate(((0,anchor),(1,anchor),(1,delta*anchor))):
                t=1+seq*.01
                s=Sample.parse(dict(version=1,sequence=seq,sent=t,valid=True,
                    position=[0,0,0],quaternion_xyzw=rotation.as_quat().tolist(),grip=grip,trigger=0))
                m.step(s,t)
                if seq==1:
                    np.testing.assert_allclose(m.r.as_matrix(),initial.as_matrix(),atol=1e-12)
            actual_delta=(m.r*initial.inv()).as_rotvec()
            np.testing.assert_allclose(actual_delta,m.basis @ delta.as_rotvec(),atol=1e-12)
    def test_reclutch_actual_feedback_and_timeout(self):
        self.feed(1,0);self.feed(1.01,1);self.feed(1.02,1,-.03)
        self.feed(1.03,0)
        self.feedback['pose'][0]=.46
        self.assertTrue(self.feed(1.04,1,-.2))
        np.testing.assert_allclose(self.logic.mapper.p,[.46,0,.4])
        self.assertFalse(self.logic.update(None,1.4,self.feedback))
        self.assertFalse(self.feed(1.41,1))
    def test_fault_requires_physical_release(self):
        self.feed(1,0);self.feed(1.01,1)
        self.feedback['fault']=True
        self.assertFalse(self.feed(1.02,1))
        self.feedback['fault']=False
        self.assertFalse(self.feed(1.03,1))
        self.feed(1.04,0);self.assertTrue(self.feed(1.05,1))
    def test_fast_hand_is_bounded_without_latching(self):
        self.feed(1,0);self.feed(1.01,1)
        self.assertTrue(self.feed(1.02,1,-.11))
        self.assertTrue(self.logic.target_limited)
        np.testing.assert_allclose(self.logic.mapper.p,[.51,0,.4])
        self.feedback['pose'][0]=.50
        self.assertTrue(self.feed(1.03,1,-.11))
        np.testing.assert_allclose(self.logic.mapper.p,[.56,0,.4])
        self.assertFalse(self.feed(1.04,0,-.11))
        self.assertEqual(self.logic.mapper.status,'released')
    def test_actual_tracking_fault_still_latches(self):
        self.feed(1,0);self.feed(1.01,1);self.feed(1.02,1,-.02)
        self.feedback['pose'][0]=.3
        self.assertFalse(self.feed(1.03,1,-.02))
        self.assertEqual(self.logic.mapper.status,'tracking_error')
    def test_tracking_jump_still_latches(self):
        self.feed(1,0);self.feed(1.01,1)
        self.assertFalse(self.feed(1.02,1,-.3))
        self.assertEqual(self.logic.mapper.status,'input_pose_jump')
        self.assertFalse(self.feed(1.03,1,-.3))
    def test_fast_rotation_is_bounded(self):
        from scipy.spatial.transform import Rotation
        self.feed(1,0);self.feed(1.01,1)
        sample=Sample.parse(dict(version=1,sequence=self.seq,sent=1.02,valid=True,
            position=[0,0,0],quaternion_xyzw=Rotation.from_euler('y',.7).as_quat().tolist(),
            grip=1,trigger=0))
        self.feedback['stamp']=1.02
        self.assertTrue(self.logic.update(sample,1.02,self.feedback))
        angle=(self.logic.mapper.r*Rotation.from_quat(self.feedback['pose'][3:]).inv()).magnitude()
        self.assertAlmostEqual(angle,.3)
        self.assertTrue(self.logic.target_limited)
    def test_model_workspace_accepts_feedback_and_target_outside_old_box(self):
        self.feedback['pose'][:3]=[.45,.4,.4]
        self.assertFalse(self.feed(1,0))
        self.assertTrue(self.feed(1.01,1))
        self.assertTrue(self.feed(1.02,1,-.02))
        np.testing.assert_allclose(self.logic.mapper.p,[.474,.4,.4])
    def test_box_workspace_still_rejects_outside_feedback(self):
        config=dict(self.logic.mapper.c,workspace_mode='box')
        self.logic=DirectLogic(config)
        self.feedback['pose'][1]=.4
        self.assertFalse(self.feed(1,0))
        self.assertEqual(self.logic.mapper.status,'feedback_outside_workspace')
    def test_protocol_and_freshness(self):
        self.assertEqual(COMMAND.size,73);self.assertEqual(FEEDBACK.size,129)
        raw=FEEDBACK.pack(1,1,0,*self.feedback['pose'],*([0]*7))
        self.assertEqual(unpack_feedback(raw,1.01)['sequence'],1)
        with self.assertRaises(ValueError):unpack_feedback(raw,1.2)
