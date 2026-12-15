import sys, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
types={t.name:get_message(t.type) for t in r.get_all_topics_and_types()}
t0=None
while r.has_next():
    tp,raw,t=r.read_next()
    if tp in ("/gnss","/gnss_pose","/filter/positionlla"): continue
    m=deserialize_message(raw,types[tp])
    if t0 is None:t0=t
    v=m.msg if tp=='/rosout' else (round(__import__('math').hypot(m.vector.x,m.vector.y)/0.44704,2) if tp=='/filter/velocity' else m.data)
    print(f"{(t-t0)/1e9:8.3f} {tp} {v}")
