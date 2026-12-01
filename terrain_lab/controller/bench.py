"""Записать один подъём известного груза на печатной голени ST3215."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time

import serial


def collect(port, record):
    def send(command):
        port.write((command+'\n').encode('ascii'))

    def receive_until(deadline):
        while time.monotonic()<deadline:
            raw=port.readline()
            if raw:
                yield raw.decode('ascii').strip()

    send('STATUS')
    for line in receive_until(time.monotonic()+2):
        if line.startswith('STATUS '):
            if 'armed=0' not in line.split() or any(s.startswith('leg=') for s in line.split()):
                raise ValueError('Приводы уже включены')
            break
    else:
        raise ValueError('Нет ответа STATUS от ESP32')

    servo=record['servo_id']
    goal=record['target_deg']
    send(f'BTEST {servo} {goal}')
    try:
        for line in receive_until(time.monotonic()+4):
            fields=line.split()
            if not fields:
                continue
            if fields[0]=='ERR':
                raise ValueError(line)
            if fields[0]=='BTEST':
                if len(fields)!=7 or int(fields[1])!=servo or float(fields[2])!=goal or 'start_deg' in record:
                    raise ValueError('Некорректное подтверждение BTEST')
                start=float(fields[3])
                if not math.isfinite(start):
                    raise ValueError('Некорректное начало хода')
                record['start_deg']=start
                record['pwm_limit'],record['speed_register'],record['acc_register']=map(int,fields[4:])
            elif fields[0]=='B':
                if len(fields)!=8 or 'start_deg' not in record or int(fields[2])!=servo or float(fields[3])!=goal:
                    raise ValueError('Некорректный кадр B')
                angle=float(fields[4]);ms=int(fields[1])
                voltage,temp,load=map(int,fields[5:])
                previous=record['samples'][-1]['ms'] if record['samples'] else -1
                if not (previous<ms<=1600 and math.isfinite(angle) and abs(angle)<=360 and
                        0<=voltage<=255 and 0<=temp<=255 and -1023<=load<=1023):
                    raise ValueError('Некорректные время, угол или телеметрия')
                record['samples'].append(dict(ms=ms,angle_deg=angle,decivolts=voltage,temp_c=temp,load=load))
            elif fields[0]=='OFF':
                if line=='OFF btest complete' and not record['samples']:
                    raise ValueError('Нет отсчётов перед завершением измерения')
                record['end']=line[4:]
                return
        raise ValueError('Не получено завершение измерения')
    finally:
        if 'end' not in record:
            send('OFF')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('port');ap.add_argument('output',type=Path)
    ap.add_argument('--id',type=int,required=True,choices=range(1,13),metavar='1…12')
    ap.add_argument('--up',type=int,choices=[-1,1],required=True,help='знак вращения, поднимающего груз')
    ap.add_argument('--mass-g',type=float,required=True,help='масса подвеса с грузом на плече 100 мм')
    ap.add_argument('--tare-g',type=float,required=True,help='эквивалентная масса рычага на плече 100 мм')
    args=ap.parse_args()
    if not all(math.isfinite(g) and 0<=g for g in (args.mass_g,args.tare_g)):
        ap.error('Требуется конечная неотрицательная масса')
    record=dict(format='terrain-bench-1',source='serial',utc=datetime.now(timezone.utc).isoformat(),servo_id=args.id,
                target_deg=args.up*12,arm_mm=100,mass_g=args.mass_g,tare_g=args.tare_g,samples=[])
    # Reserve a new record before opening the port or allowing any movement.
    with args.output.open('x',encoding='utf-8') as out:
        try:
            with serial.Serial(args.port,460800,timeout=.12,write_timeout=.3) as port:
                time.sleep(1.8);port.reset_input_buffer()
                collect(port,record)
        except (OSError,ValueError,KeyboardInterrupt) as err:
            record['end']='interrupted: '+(str(err) or type(err).__name__)
        finally:
            json.dump(record,out,ensure_ascii=False,allow_nan=False)
    print(f"{args.output} · {len(record['samples'])} отсчётов · {record['end']}")
    return 0 if record['end']=='btest complete' else 1


if __name__=='__main__':
    raise SystemExit(main())
