"""Записать четырёхсекундный шаг одной закреплённой лапы ST3215 через USB ESP32."""
import argparse
import binascii
from datetime import datetime, timezone
import json
from pathlib import Path
import struct
import time

import serial

LEGS = ('FL','FR','RL','RR')
FRAME = struct.Struct('<IH3h3h3h3B3BBB')
COUNT = 201


def decode(line, leg, count, last_us):
    payload = line.removeprefix('L1 ')
    if len(payload) != 2*FRAME.size+4:
        raise ValueError('Неверная длина L1')
    packet = bytes.fromhex(payload[:-4])
    if binascii.crc_hqx(packet, 0xffff) != int(payload[-4:], 16):
        raise ValueError('Контрольная сумма L1')
    us, seq, *v = FRAME.unpack(packet)
    if v[-1] != LEGS.index(leg) or seq != count or not last_us < us or not (seq+1)*20000 <= us < (seq+2)*20000 or count >= COUNT:
        raise ValueError('Непоследовательный кадр L1 или другая лапа')
    if v[-2] not in range(4) or any(abs(x)>36000 for x in v[:6]) or any(abs(x)>1023 for x in v[6:9]):
        raise ValueError('Некорректные показания L1')
    if any(not 102 <= x <= 127 for x in v[9:12]) or any(x>=65 for x in v[12:15]):
        raise ValueError('Некорректные питание или температура L1')
    return dict(us=us, target=[x/100 for x in v[:3]], measured=[x/100 for x in v[3:6]],
                load=v[6:9], decivolts=v[9:12], temp_c=v[12:15], fault=v[-2])


def collect(port, record):
    leg, samples = record['leg'], record['samples']
    def send(line):
        port.write((line+'\n').encode('ascii'))
    def read():
        return port.readline().decode('ascii').strip()
    send('STATUS')
    deadline=time.monotonic()+2
    while time.monotonic()<deadline:
        state=read().split()
        if state[:1]==['STATUS']:
            if 'armed=0' not in state or any(x.startswith('leg=') for x in state):
                raise ValueError('Контроллер занят')
            break
    else:
        raise ValueError('Нет ответа STATUS')
    ready=False
    may_move=True
    try:
        press=record.get('test')=='press'
        ready_type='PRESS' if press else 'LEG'
        send(('LEGPRESS ' if press else 'LEGTEST ')+leg)
        next_keep=time.monotonic()
        deadline=next_keep+6
        while time.monotonic()<deadline:
            if ready and time.monotonic()>=next_keep:
                send('LEGKEEP')
                next_keep=time.monotonic()+.10
            line=read()
            if line.startswith('ERR '):
                if not ready:may_move=False
                raise ValueError(line)
            if line.startswith(('LEG READY ','PRESS READY ')):
                if ready or line!=f'{ready_type} READY {leg} {COUNT} 270':
                    raise ValueError('Неверное подтверждение стенда')
                ready=True
            elif line.startswith('L1 '):
                if not ready:raise ValueError('Кадр до подтверждения движения')
                samples.append(decode(line,leg,len(samples),samples[-1]['us'] if samples else -1))
            elif line.startswith('OFF '):
                may_move=False
                end=line[4:]
                if end=='leg complete' and (len(samples)!=COUNT or any(f['fault'] for f in samples)):
                    raise ValueError('Неполная запись шага')
                if end.startswith('leg tracking') and not (samples and samples[-1]['fault'] and
                        end==f"leg tracking id={3*LEGS.index(leg)+samples[-1]['fault']}"):
                    raise ValueError('Причина остановки не совпадает с кадром')
                record['end']=end
                return
        raise ValueError('Контроллер не подтвердил завершение')
    finally:
        if may_move:send('OFF')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port')
    parser.add_argument('leg',type=str.upper,choices=LEGS)
    parser.add_argument('output',type=Path)
    parser.add_argument('--shoulder',choices=('printed','metal'),help='Тип установленного плеча для записи и воспроизведения')
    parser.add_argument('--press',action='store_true',help='Закреплённый корпус, стопа на 1 мм над весами. Нажать вниз на 4 мм и вернуться.')
    args=parser.parse_args()
    record=dict(format='terrain-leg-1',source='serial',leg=args.leg,
                utc=datetime.now(timezone.utc).isoformat(),samples=[])
    if args.press:record['test']='press'
    if args.shoulder:record['shoulder']=args.shoulder
    with args.output.open('x',encoding='utf-8') as out:
        try:
            with serial.Serial(args.port,460800,timeout=.04,write_timeout=.25) as port:
                time.sleep(1.8);port.reset_input_buffer()
                collect(port,record)
        except (OSError,ValueError,KeyboardInterrupt) as e:
            record['end']='interrupted: '+(str(e) or type(e).__name__)
        finally:
            json.dump(record,out,ensure_ascii=False,allow_nan=False)
    print(f"{args.output} · {len(record['samples'])} кадров · {record['end']}")
    return 0 if record['end']=='leg complete' else 1

if __name__=='__main__':
    raise SystemExit(main())
