"""List all DBC messages to answer 20-vs-15 question."""
import sys

sys.path.insert(0, "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10")
import cantools

db = cantools.database.load_file(
    "/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10/haima_w10.dbc")
print(f"total={len(db.messages)}")
for m in sorted(db.messages, key=lambda x: x.frame_id):
    print(f"{m.frame_id:03X} {m.name:28s} DLC={m.length}")
