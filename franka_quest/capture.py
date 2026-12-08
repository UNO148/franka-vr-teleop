"""Read Quest controller data through NVIDIA Isaac Capture (Python >=3.11)."""
import argparse
import json
import math
import socket
import time


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return [w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z]


def yaw_rotate(p, angle):
    c, s = math.cos(angle), math.sin(angle)
    return [c*p[0]+s*p[2],p[1],-s*p[0]+c*p[2]]


class DesktopFrame:
    """Calibrate on 0.5 s of released buttons and a stationary, tracked head.

    User stands facing the headset. User forward is opposite the headset's
    horizontal forward. Controller active-tracking flags are not exposed by
    the current SDK; head tracking alone cannot establish controller visibility.
    """
    def __init__(self):
        self.reference = None
        self.candidate = None
        self.since = None
        self.status = 'waiting_for_desktop_calibration'

    def invalidate(self, data, reason):
        self.reference = self.candidate=self.since=None
        self.status = reason
        return dict(data,valid=False,grip=0.,trigger=0.)

    @staticmethod
    def moved(a, b):
        distance=math.sqrt(sum((x-y)**2 for x,y in zip(a[0],b[0])))
        dot=min(1.,abs(sum(x*y for x,y in zip(a[1],b[1]))))
        return distance>.02 or 2*math.acos(dot)>math.radians(5)

    def apply(self, data, head, now):
        if head is None or not head.is_valid or not head.is_tracked:
            return self.invalidate(data,'desktop_head_tracking_lost')
        p, q = head.pose.position, head.pose.orientation
        pos = [p.x, p.y, p.z]
        rot = [q.x, q.y, q.z, q.w]
        norm=math.sqrt(sum(x*x for x in rot))
        if not all(math.isfinite(x) for x in pos+rot) or not .95<=norm<=1.05:
            return self.invalidate(data,'desktop_invalid_head_pose')
        rot = [x / norm for x in rot]
        state = (pos, rot)
        if self.reference is not None and self.moved(self.reference,state):
            return self.invalidate(data,'desktop_head_moved_release_to_calibrate')
        if not data['valid']:
            # A controller dropout does not change the fixed desktop frame.
            # Keep it only while the head remains tracked and stationary. The
            # arm mapper still requires a valid released grip before re-engaging.
            self.candidate = self.since=None
            self.status = 'desktop_controller_invalid'
            return dict(data,valid=False,grip=0.,trigger=0.)
        if self.reference is None:
            if data['grip']>=.1 or data['trigger']>=.05:
                return self.invalidate(data,'desktop_release_buttons_to_calibrate')
            if self.candidate is None or self.moved(self.candidate,state):
                self.candidate = state
                self.since = now
            if now-self.since<.5:
                self.status = 'waiting_for_desktop_calibration'
                return dict(data,valid=False,grip=0.,trigger=0.)
            x,y,z,w=rot
            # World-space headset forward (-Z), projected onto the floor.
            fx = -2 * (x*z + w*y)
            fz = -(1 - 2*(x*x + y*y))
            if math.hypot(fx,fz)<.5:
                return self.invalidate(data,'desktop_point_cameras_toward_user')
            self.angle = -math.atan2(fx,fz)
            self.reference = state
        relative=[x-y for x,y in zip(data['position'],self.reference[0])]
        turn=[0.,math.sin(self.angle/2),0.,math.cos(self.angle/2)]
        self.status = 'desktop_frame_ready'
        return dict(data,position=yaw_rotate(relative,self.angle),
                    quaternion_xyzw=multiply(turn,data['quaternion_xyzw']))


def packet(snapshot, sequence):
    valid = snapshot is not None and snapshot.grip_pose.is_valid
    result = dict(version=1, sequence=sequence, sent=time.monotonic(), valid=bool(valid),
                  position=[0, 0, 0], quaternion_xyzw=[0, 0, 0, 1], grip=0., trigger=0.)
    if valid:
        p = snapshot.grip_pose.pose.position
        q = snapshot.grip_pose.pose.orientation
        result.update(position=[p.x, p.y, p.z], quaternion_xyzw=[q.x, q.y, q.z, q.w],
                      grip=float(snapshot.inputs.squeeze_value),
                      trigger=float(snapshot.inputs.trigger_value))
    return result


def desktop_packet(snapshot, sequence, head, frame):
    # Installed Isaac Capture returns HeadPose directly, or None when inactive.
    data = packet(snapshot, sequence)
    return frame.apply(data, head, data['sent'])


def main():
    # Delayed imports allow unit tests and --help without NVIDIA binaries.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--hand", choices=["left", "right"], default="right")
    parser.add_argument('--desktop-facing-user',action='store_true',
                        help='Fixed desk HMD facing the user; calibrate with buttons released')
    parser.add_argument("--duration", type=float, default=0, help="Seconds after session opens; 0 runs until Ctrl+C")
    parser.parse_known_args()
    import isaaccapture.deviceio as deviceio
    import isaaccapture.oxr as oxr
    from isaaccapture.cloudxr import CloudXRLauncher

    CloudXRLauncher.add_launcher_arguments(parser)
    args = parser.parse_args()
    if not 0 <= args.duration < float("inf"):
        parser.error("duration must be finite and non-negative")
    tracker = deviceio.ControllerTracker()
    trackers = [tracker]
    head_tracker = deviceio.HeadTracker() if args.desktop_facing_user else None
    frame = None
    if head_tracker is not None:
        frame = DesktopFrame()
        trackers.append(head_tracker)
    extensions = deviceio.DeviceIOSession.get_required_extensions(trackers)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        with CloudXRLauncher.launch_context(args):
            with oxr.OpenXRSession("FrankaQuestPreview", extensions) as xr:
                with deviceio.DeviceIOSession.run(trackers, xr.get_handles()) as session:
                    getter = getattr(tracker, f"get_{args.hand}_controller")
                    seq = 0
                    start = time.monotonic()
                    last_log = start - 1
                    try:
                        while not args.duration or time.monotonic() - start < args.duration:
                            session.update()
                            snapshot = getter(session)
                            if frame is not None:
                                head = head_tracker.get_head(session)
                                data = desktop_packet(snapshot, seq, head, frame)
                            else:
                                data = packet(snapshot, seq)
                            sock.sendto(json.dumps(data, allow_nan=False).encode(),
                                        ("127.0.0.1", args.port))
                            if time.monotonic() - last_log >= 1:
                                print(f"{args.hand}: valid={data['valid']} grip={data['grip']:.2f} "
                                      f"trigger={data['trigger']:.2f} packets={seq} "
                                      f"frame={frame.status if frame else 'stage'}", flush=True)
                                last_log = time.monotonic()
                            seq += 1
                            time.sleep(1 / 90)
                    except KeyboardInterrupt:
                        pass
                    finally:
                        sock.sendto(json.dumps(packet(None, seq)).encode(), ("127.0.0.1", args.port))


if __name__ == "__main__":
    main()
