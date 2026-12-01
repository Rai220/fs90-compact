"""Serial terminal for the 12-axis ESP32. Requires pyserial. Capture starts at ARM frame zero."""
import argparse
import binascii
import json
import queue
import struct
import sys
import math
import os
import threading
import time
from pathlib import Path
import serial

PACKET = struct.Struct("<I48f5Ii12h12B12B")
KNEE_PACKET = struct.Struct(PACKET.format+"fI")

def frame(line, expected):
    fields = line.split()
    extra = {}
    if fields[0] in {"F2","F3"} and len(fields) == 2:
        layout=KNEE_PACKET if fields[0]=="F3" else PACKET
        body = fields[1]
        if len(body) != layout.size * 2 + 4:
            raise ValueError(f"Truncated {fields[0]} frame {expected}")
        packet = bytes.fromhex(body[:-4])
        if binascii.crc_hqx(packet, 0xffff) != int(body[-4:], 16):
            raise ValueError(f"CRC mismatch in {fields[0]} frame {expected}")
        sequence, *values = layout.unpack(packet)
        v = values[:48]
        if layout is KNEE_PACKET:
            base,flags=values[90:92]
            if not .44999<=base<=1.35001 or flags>31 or (flags&15 and not flags&16):
                raise ValueError(f"Invalid knee cadence in frame {expected}")
            extra["kneeCadence"]=dict(baseHz=base,legs=flags&15)
        start, late, env, bus, work, outcome = values[48:54]
        if env + bus > work or outcome not in range(16) or (outcome == 0 and late + work >= 20000):
            raise ValueError(f"Inconsistent ESP32 cycle {expected}")
        extra["cycle"] = dict(start_us=start, late_us=late, environment_us=env, feedback_us=bus,
                              work_us=work, outcome=outcome)
        extra["servo"] = dict(load=values[54:66], voltage_v=[x/10 for x in values[66:78]],
                             temperature_c=values[78:90])
        if 1 <= outcome <= 12:
            joint = outcome - 1
            extra["cutout"] = dict(reason="tracking", joint=joint, error_deg=abs(v[36+joint]-v[11+joint]), time_s=start/1e6)
        elif outcome:
            extra["cutout"] = dict(reason={13:"imu",14:"deadline_before_target",15:"deadline_after_target"}[outcome],time_s=start/1e6)
    elif fields[0] == "F" and len(fields) == 50:
        sequence = int(fields[1])
        v = list(map(float, fields[2:]))
    else:
        raise ValueError(f"Incomplete serial frame {expected}")
    if sequence != expected or not all(map(math.isfinite, v)):
        raise ValueError(f"Invalid sequence or measurement in frame {expected}")
    return dict(time=expected * .02, raw=v[:11], measured=v[11:23],
                command=dict(forward=v[23], side=v[24], yaw=v[25], hz=v[26], adaptive=bool(v[27]),
                             **({"requestedHz":0} if "kneeCadence" in extra and flags&16 else {})),
                out=dict(state=int(v[28]), reason=int(v[29]), attempts=int(v[30]), speed=v[31],
                         relief=v[32], roll=v[33], pitch=v[34], valid=int(v[35]), angles=v[36:48]), **extra)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port");parser.add_argument("--record",type=Path)
    parser.add_argument('--shoulder',choices=('printed','metal'),help='Исполнение плеч для воспроизведения записи в полигоне')
    args=parser.parse_args()
    if args.record and args.record.exists():
        parser.error("Файл записи уже существует")
    with serial.Serial(args.port,460800,timeout=.025,write_timeout=.15) as port:
        time.sleep(1.8);port.reset_input_buffer()
        record_revision=[None];record_bus=[None];arm_pose=None;knee_mode=False
        shutdown=threading.Event();lock=threading.Lock();frames=[];faults=[]
        off_ack=threading.Event();closing=threading.Event();armed_once=threading.Event()
        arm_requested=False
        end_reason=[None]
        neutral=(0,0,0);cadence=0.;auto_supported=threading.Event()
        desired=[(neutral,0.)];active=[False]
        def send(text):
            with lock:port.write((text+"\n").encode("ascii"))
        def send_drive():
            with lock:
                if not active[0] or closing.is_set():return
                axes,until=desired[0]
                f,s,y=axes if time.monotonic()<until else neutral
                frequency=cadence if cadence or auto_supported.is_set() else .85
                port.write(f"DRIVE {f} {s} {y} {frequency:g} 1\n".encode("ascii"))
        def io():
            nonlocal arm_pose,knee_mode
            buffer=bytearray();heartbeat=0.;selected_bus=None;selected_revision=None
            try:
                while not shutdown.is_set():
                    chunk=port.read(max(1,port.in_waiting))
                    buffer.extend(chunk)
                    while b"\n" in buffer:
                        raw,_,rest=buffer.partition(b"\n");buffer=bytearray(rest)
                        text=raw.decode("ascii",errors="replace").strip()
                        if text.startswith(("F ","F2 ","F3 ")):
                            if args.record:
                                item=frame(text,len(frames))
                                if ("kneeCadence" in item)!=knee_mode or (frames and ("cycle" in frames[-1]) != ("cycle" in item)):
                                    raise ValueError("Serial framing changed during recording")
                                if "cycle" in item:
                                    stamp=item["cycle"]["start_us"]
                                    if (not frames and stamp!=0) or (frames and stamp<=frames[-1]["cycle"]["start_us"]):
                                        raise ValueError("ESP32 clock discontinuity")
                                frames.append(item)
                                if len(frames)>=9000:raise ValueError("Достигнут предел записи 180 секунд")
                        elif text:
                            if text.startswith("TRACE READY "):selected_revision=text.removeprefix("TRACE READY ")
                            if text in {"BUS ACTIVE GROUP","BUS ACTIVE SINGLE"}:selected_bus=text.split()[-1].lower()
                            if text=="CAPS HZ_AUTO":auto_supported.set()
                            if text=="CADENCE ACTIVE KNEE":knee_mode=True
                            if text.startswith("ARMPOSE "):
                                parts=text.split()
                                angles=[float(x) for x in parts[1:]]
                                if len(angles)!=2 or not all(math.isfinite(x) and abs(x)<=.601 for x in angles):
                                    raise ValueError("Invalid ARM attitude")
                                arm_pose=angles
                            if text=="ARMED":
                                record_bus[0]=selected_bus;record_revision[0]=selected_revision
                                active[0]=True;armed_once.set();off_ack.clear()
                            if text.startswith("OFF "):
                                if active[0]:end_reason[0]=text[4:]
                                active[0]=False;off_ack.set()
                            if text.startswith("TRACE END "):faults.append(text)
                            print(text,flush=True)
                    if active[0] and not closing.is_set() and time.monotonic()-heartbeat>.20:
                        send_drive();heartbeat=time.monotonic()
            except (OSError,ValueError,serial.SerialException) as exc:
                faults.append(str(exc));active[0]=False
                try:send("OFF")
                except (OSError,serial.SerialException):pass
                print(exc,flush=True);shutdown.set()
        worker=threading.Thread(target=io,daemon=True);worker.start()
        print("RADIO ON|INFO|OFF, SCAN, GAIT STRIDE|TRAVERSE|AUTO|CRAWL|EDGE|CLEARANCE|PARK|BANK|NORMAL, CADENCE KNEE|SLOPE, BUS AUTO|GROUP|SINGLE, TIMING, STATUS, SENSE, CAL id знак, BENCH id угол, ARM, W/S, A/D, Q/E, HZ AUTO, HZ 0.65, RUN W 8, STOP, OFF, EXIT. Движение действует 0,4 с за нажатие.")
        keys={"W":(1,0,0),"S":(-1,0,0),"A":(0,1,0),"D":(0,-1,0),"Q":(0,0,1),"E":(0,0,-1)}
        commands=queue.Queue()
        def read_commands():
            # The daemon may still be waiting for a keystroke when the serial link closes.
            # A separate FileIO handle keeps interpreter shutdown independent of sys.stdin's buffered lock.
            with os.fdopen(os.dup(sys.stdin.fileno()),"r",encoding=sys.stdin.encoding or "utf-8") as source:
                for text in source:commands.put(text)
            commands.put("EXIT")
        threading.Thread(target=read_commands,daemon=True).start()
        try:
            while not shutdown.is_set():
                try:cmd=commands.get(timeout=.10).strip().upper()
                except queue.Empty:continue
                if shutdown.is_set() or cmd=="EXIT":break
                parts=cmd.split()
                if len(parts)==2 and parts[0]=="HZ":
                    try:requested=0. if parts[1]=="AUTO" else float(parts[1].replace(",","."))
                    except ValueError:requested=0
                    if parts[1]!="AUTO" and not .45<=requested<=1.35:print("Допустимая частота 0,45–1,35 Гц");continue
                    cadence=requested;send_drive()
                    if cadence==0 and active[0] and not auto_supported.is_set():print("Для этой прошивки пульт использует 0,85 Гц")
                    else:print("Автоматическая частота шага" if cadence==0 else f"Частота шага {cadence:g} Гц")
                elif cmd in keys or (len(parts)==3 and parts[0]=="RUN" and parts[1] in keys):
                    key=cmd if cmd in keys else parts[1]
                    try:duration=.4 if cmd in keys else float(parts[2])
                    except ValueError:duration=0
                    if not 0<duration<=36:print("Длительность от 0 до 36 с");continue
                    if active[0]:
                        desired[0]=(keys[key],time.monotonic()+duration);send_drive()
                elif cmd=="ARM":
                    if active[0]:print("Приводы уже включены");continue
                    if args.record and armed_once.is_set():print("Одна запись содержит одну сессию ARM");continue
                    desired[0]=(neutral,0.)
                    arm_pose=None;knee_mode=False;arm_requested=True;off_ack.clear();auto_supported.clear()
                    if args.record:send("LOG 1")
                    send("ARM")
                elif cmd in {"RADIO ON","RADIO OFF","RADIO INFO","STOP","OFF","STATUS","SCAN","SENSE","TIMING","BUS AUTO","BUS GROUP","BUS SINGLE","GAIT STRIDE","GAIT TRAVERSE","GAIT AUTO","GAIT CRAWL","GAIT EDGE","GAIT CLEARANCE","GAIT PARK","GAIT BANK","GAIT NORMAL","CADENCE KNEE","CADENCE SLOPE"} or cmd.startswith(("CAL ","BENCH ","FLOW ","LEFT ")):
                    if cmd in {"STOP","OFF"}:desired[0]=(neutral,0.)
                    send(cmd)
                else:print("Неизвестная команда")
        except (KeyboardInterrupt,EOFError):pass
        finally:
            closing.set()
            awaiting_off=arm_requested and not off_ack.is_set()
            try:
                send("OFF")
                if awaiting_off and not shutdown.is_set() and not off_ack.wait(.5):
                    faults.append("OFF acknowledgement missing")
            except (OSError,serial.SerialException):pass
            shutdown.set();worker.join(.5)
        if args.record and (frames or armed_once.is_set()):
            v=dict(format="terrain-trace-2",source="hardware",config=dict(mode="flat",seed=0,height=0,mass=1.33,voltage=10.5,noise=False,fault="none"),
                   frames=frames,capture_warnings=faults,capture_end=end_reason[0])
            if args.shoulder:
                v["config"]["shoulder"]=args.shoulder
                if args.shoulder=="printed":v["config"]["mass"]=1.35  # Nominal assembly mass, kg.
            if arm_pose is not None:v["config"]["armPose"]=arm_pose
            if knee_mode:v["config"]["kneeCadence"]=True
            if record_bus[0]:v["feedback_bus"]=record_bus[0]
            if record_revision[0]:v["config"]["revision"]=record_revision[0]
            with args.record.open("x") as out:json.dump(v,out,allow_nan=False,separators=(",",":"))
            print(f"Сохранено {len(frames)} непрерывных кадров от ARM: {args.record}")
if __name__=="__main__":main()
