import cantools

db = cantools.database.load_file("/home/wan/autonomous/communication/s120/communication_utilities/platform/haima_w10/haima_w10.dbc")

tests = [
    (118, {
        "MOD_Drv_Active": 1, "MOD_Drv_CtrlMode": 1, "MOD_Drv_TgtGear": 1,
        "MOD_Drv_TgtPedpos": 0, "MOD_Drv_TgtVehSpd0": 10.0, "MOD_Drv_VehSpdLimit": 10.0,
        "MOD_Drive_TakeoverConfirm": 0, "MOD_USR_Cmd": 0,
        "MOD_DrvCmd0_RollCnt": 5, "MOD_DrvCmd0_Checksum": 0,
    }),
    (117, {
        "MOD_Str_Active": 1, "MOD_Str_CtrlMode": 0, "MOD_Str_TgtAngle": 5.0,
        "MOD_Str_TgtAngleSpd": 20.0, "MOD_StrCmd_RollCnt": 3, "MOD_StrCmd_Checksum": 0,
    }),
    (115, {
        "MOD_Brk_Active": 1, "MOD_Brk_CtrlMode": 0, "MOD_Brk_TgtPedpos": 20.0,
        "MOD_Brk_TgtPress": 0.0, "MOD_BrkCmd_RollCnt": 7, "MOD_BrkCmd_Checksum": 0,
    }),
    (116, {
        "MOD_Prk_Active": 1, "MOD_Prk_Enable": 1, "MOD_PrkCmd_RollCnt": 1, "MOD_PrkCmd_Checksum": 0,
    }),
]

lsb = {"MOD_Drv_TgtVehSpd0": 0.01, "MOD_Str_TgtAngle": 0.005, "MOD_Str_TgtAngleSpd": 0.2,
       "MOD_Brk_TgtPedpos": 0.4, "MOD_Brk_TgtPress": 0.01, "MOD_Drv_TgtPedpos": 1.0}
fail = 0
for fid, vals in tests:
    msg = db.get_message_by_frame_id(fid)
    raw = bytearray(msg.encode(vals))
    raw[7] = (sum(raw[:7]) ^ 0xFF) & 0xFF
    raw = bytes(raw)
    dec = msg.decode(raw, decode_choices=False)
    print(f"ID {fid}: {raw.hex(' ')}")
    for k, v in vals.items():
        if "RollCnt" in k or "Checksum" in k:
            continue
        back = dec[k]
        err = abs(back - v)
        limit = 0.5 * lsb.get(k, 1.0)
        ok = err <= limit
        if not ok:
            fail += 1
        print(f"  {k}: in={v} out={back} err={err:.6f} limit={limit} {'OK' if ok else 'FAIL'}")
print("L1 RESULT:", "PASS" if fail == 0 else f"FAIL ({fail})")
