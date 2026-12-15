import time, rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
rclpy.init(); n = Node("dbw_test_client")
pub_eng = n.create_publisher(Bool, "/dbw/engage", 10)
pub_st = n.create_publisher(Float32, "/dbw/steering_cmd", 10)
pub_acc = n.create_publisher(Float32, "/dbw/accel_cmd", 10)
pub_brk = n.create_publisher(Float32, "/dbw/brake_cmd", 10)
S = {"state": "?", "engaged": None, "ang": None}
n.create_subscription(String, "/dbw/state", lambda m: S.__setitem__("state", m.data), 50)
n.create_subscription(Bool, "/dbw/engaged", lambda m: S.__setitem__("engaged", m.data), 50)
n.create_subscription(Float32, "/dbw/steering_meas", lambda m: S.__setitem__("ang", m.data), 50)
T0 = time.time(); steer = 0.0; streaming = True
def log(msg): print(f"{time.time()-T0:6.2f}  {msg}", flush=True)
def run(sec, label):
    log(f">>> {label}")
    t_end = time.time() + sec; nxt = time.time(); nlog = time.time()
    while time.time() < t_end:
        if streaming and time.time() >= nxt:
            pub_st.publish(Float32(data=steer)); pub_acc.publish(Float32(data=0.0)); pub_brk.publish(Float32(data=0.0)); nxt += 0.05
        rclpy.spin_once(n, timeout_sec=0.01)
        if time.time() >= nlog:
            log(f"    state {S['state']:4s} engaged {S['engaged']}  angle {S['ang']}"); nlog += 0.5
        if S["state"] == "TRIP": raise RuntimeError("TRIP")
try:
    run(2.0, "streaming zero commands (not engaged)")
    pub_eng.publish(Bool(data=True)); run(2.0, "ENGAGE via /dbw/engage true")
    for d in (20.0, 0.0, -20.0, 0.0):
        steer = d; run(2.5, f"steer {d:+.0f} deg")
    streaming = False; run(2.0, "STOP publishing commands (watchdog test, engage still requested)")
except RuntimeError as e:
    log(f">>> aborted: {e}")
finally:
    streaming = False
    for _ in range(3): pub_eng.publish(Bool(data=False)); rclpy.spin_once(n, timeout_sec=0.05)
    run(1.0, "engage false")
    n.destroy_node(); rclpy.shutdown()
