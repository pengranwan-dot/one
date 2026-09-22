import sqlite3
import argparse
import sys
import os
import struct
import numpy as np

# We need to add the path to the autonomous_proto python lib so we can import it
sys.path.append(os.path.join(os.path.dirname(__file__), 'communication_utilities_base', 'autonomous_proto', 'python_lib', 'src'))
import autonomous_proto

def deserialize_ros2_uint8multiarray(cdr_data):
    """
    ROS2 std_msgs/msg/UInt8MultiArray CDR deserialization.
    
    CDR sequence:
    - 4 bytes alignment
    - MultiArrayLayout layout (empty usually)
    - 4 bytes sequence length
    - byte array
    
    Simplified parsing assuming small padding and structure mapping.
    """
    try:
        # Check endianness (1st byte is 0=BE, 1=LE)
        # Actually ROS2 CDR starts with {0x00, 0x01, 0x00, 0x00}
        
        # The data byte array of UInt8MultiArray usually starts after 
        # Layout (dim sizes, data offsets) and vector length.
        # Let's search for the actual Protobuf payload magically. 
        # Protobuf messages usually start with tag bytes or length. 
        # But cleanly, let's just parse the ROS sequence backwards.
        
        # Find the length of the vector
        # Working from the back, if it's just raw data
        # Let's just try to parse the entire message using betterproto from the back since ROS adds headers
        
        # In std_msgs/UInt8MultiArray, the payload length is an int32 before the payload.
        if len(cdr_data) < 16:
            return None
            
        vector_len = struct.unpack('<I', cdr_data[-len(cdr_data)-4:-len(cdr_data)])[0] # Incorrect offset, let's find it.
        pass
    except Exception as e:
        return None

def extract_protobuf_payload(cdr_data):
    """
    Given a ROS2 CDR byte array for std_msgs/msg/UInt8MultiArray, extracts the underlying data.
    ROS2 puts a few headers. The actual bytes array has its length prepended as uint32.
    """
    if len(cdr_data) < 8:
        return None
        
    # Hacky but reliable way for std_msgs/UInt8MultiArray if layout is empty:
    # CDR header is 4 bytes: 00 01 00 00
    # Then layout struct (std_msgs/MultiArrayLayout) 
    # dim sequence length (uint32) = 0 typically
    # data_offset (uint32) = 0
    # vector sequence length (uint32) = N
    # byte 0 ... byte N-1
    
    try:
        # Search backward for the length of the trailing data that matches the remaining length
        for i in range(len(cdr_data) - 4):
            length = struct.unpack('<I', cdr_data[i:i+4])[0]
            if length == len(cdr_data) - (i + 4):
                return cdr_data[i+4:]
    except:
        pass
        
    return None

def analyze_bag(bag_path):
    print(f"Analyzing {bag_path} ...")
    db_path = os.path.join(bag_path, f"{os.path.basename(os.path.normpath(bag_path))}_0.db3")
    if not os.path.exists(db_path):
        db3_files = [f for f in os.listdir(bag_path) if f.endswith('.db3')]
        if not db3_files:
            print(f"No .db3 file found in {bag_path}")
            return
        db_path = os.path.join(bag_path, db3_files[0])

    try:
        conn = sqlite3.connect(db_path)
        cursor = conn.cursor()
    except Exception as e:
        print(f"Failed to open sqlite DB: {e}")
        return

    cursor.execute("SELECT id, name FROM topics WHERE name IN ('/vehicle_state', '/control', '/gpsdata', '/imudata');")
    topics = cursor.fetchall()
    topic_ids = {name: t_id for t_id, name in topics}
    
    # 1. Fetch Vehicle State and Control commands
    vs_data = []
    ctrl_data = []
    
    if '/vehicle_state' in topic_ids:
        cursor.execute("SELECT timestamp, data FROM messages WHERE topic_id = ?", (topic_ids['/vehicle_state'],))
        for ts, data in cursor.fetchall():
            pb_bytes = extract_protobuf_payload(data)
            if pb_bytes:
                try:
                    vs = autonomous_proto.VehicleState().parse(pb_bytes)
                    vs_data.append((ts, vs))
                except:
                    pass
    
    if '/control' in topic_ids:
        cursor.execute("SELECT timestamp, data FROM messages WHERE topic_id = ?", (topic_ids['/control'],))
        for ts, data in cursor.fetchall():
            pb_bytes = extract_protobuf_payload(data)
            if pb_bytes:
                try:
                    ctrl = autonomous_proto.Control().parse(pb_bytes)
                    ctrl_data.append((ts, ctrl))
                except:
                    pass

    conn.close()

    print(f"Parsed {len(vs_data)} VehicleState messages.")
    print(f"Parsed {len(ctrl_data)} Control messages.")
    
    if len(vs_data) == 0 or len(ctrl_data) == 0:
        print("Not enough parsed data for analysis.")
        return

    # Extract Steer / Curvature arrays
    # Assuming control gives target curvature/steer and vehicle_state gives actual
    vs_ts = [item[0] for item in vs_data]
    ctrl_ts = [item[0] for item in ctrl_data]
    
    print("\n--- Summary ---")
    # Time diff in nanoseconds -> seconds
    duration = (max(vs_ts) - min(vs_ts)) / 1e9
    print(f"Bag Duration: {duration:.2f} seconds")
    
    # Since I don't know the exact protobuf fields (they might be steer_angle, curvature),
    # I am going to dump the available fields in the first message
    print("\nFields in Control message:")
    print(ctrl_data[0][1].to_dict().keys())
    
    print("\nFields in VehicleState message:")
    print(vs_data[0][1].to_dict().keys())
    
    print("\nPlease modify the script to map the correct variables (e.g. ctrl.steer_angle and vs.steer_angle) to plot / compute latency and ratios.")

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python3 steer_analysis_advanced.py <bag_directory>")
        sys.exit(1)
    
    analyze_bag(sys.argv[1])
