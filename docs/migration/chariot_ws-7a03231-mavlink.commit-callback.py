# Keep the subject line and the Co-Authored-By trailers. Subjects that named people, hosts or results get a
# neutral one, by original commit. The bodies stay in the archive.
import re
subjects = {
    b"85b7feb": b"mavlink: whole-dialect frame check; request feed; connector edge cases",
    b"66a3248": b"mavlink: node-level SITL test; the request feed gets its own message type",
    b"5d0e875": b"mavlink transport: rpmsg tty semantics",
    b"c7f3f0b": b"mavcli: rc-override --msgs (watch the outputs on the same link while streaming)",
    b"3b8018a": b"mavcli session: one process, one link, commands as JSON lines on stdin",
    b"5762e8b": b"mavcli monitor: LOCAL_POSITION_NED and GLOBAL_POSITION_INT with their fields",
    b"d89b4e1": b"test/node: the chair plant as SITL physics (MODEL=chair)",
    b"5e00636": b"test/node: MODEL=chair loads the chair's ArduRover parameter set",
}
lines = commit.message.split(b"\n")
subject = subjects.get(commit.original_id[:7], lines[0])
trailers = [l for l in lines[1:] if l.startswith(b"Co-Authored-By:")]
commit.message = subject + b"\n" + (b"\n" + b"\n".join(trailers) + b"\n" if trailers else b"")
