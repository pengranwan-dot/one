import sqlite3
import argparse
import sys
import os

# We will read from the DB3 directly (without needing ROS2 installed in this env)
def analyze_bag(bag_path):
    print(f"Analyzing {bag_path} ...")
    db_path = os.path.join(bag_path, f"{os.path.basename(bag_path)}_0.db3")
    if not os.path.exists(db_path):
        # Fallback if the db3 has a different name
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

    # We want to identify the topic ID for /vehicle_state
    cursor.execute("SELECT id, name FROM topics WHERE name IN ('/vehicle_state', '/control');")
    topics = cursor.fetchall()
    topic_ids = {name: t_id for t_id, name in topics}
    
    if '/vehicle_state' not in topic_ids:
        print("Topic /vehicle_state not found in this bag.")
        return

    vs_id = topic_ids['/vehicle_state']
    
    # In ROS2 rosbags (sqlite3), the messages are in the 'messages' table.
    # The 'data' column contains the CDR-serialized payload.
    # We will compute the average over the whole bag to smooth out noise.
    cursor.execute("SELECT data FROM messages WHERE topic_id = ?", (vs_id,))
    messages = cursor.fetchall()
    
    if not messages:
        print("No messages found for /vehicle_state")
        return
        
    print(f"Found {len(messages)} messages for /vehicle_state. Will require Protobuf parsing for exact K values.")
    
    # As the data type is std_msgs/msg/UInt8MultiArray, the actual inner payload is protobuf from communication_utilities
    # We will need the protoc definition to decode it.
    conn.close()

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python3 steer_analysis.py <bag_directory>")
        sys.exit(1)
    
    analyze_bag(sys.argv[1])
