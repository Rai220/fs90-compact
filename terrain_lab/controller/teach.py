"""Калибровка трёх энкодеров ST3215 движением лапы вручную через USB ESP32."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import time

import serial

LEGS = ('FL', 'FR', 'RL', 'RR')
MOVES = (
    'Отведите лапу наружу от корпуса',
    'Поверните бедро вперёд по ходу робота',
    'Разогните колено, увеличив угол между бедром и голенью',
)
RETRY = {
    'moving': 'Сустав двигался во время чтения. Удерживайте позу неподвижно.',
    'wrap': 'Нейтраль близка к переходу энкодера через ноль. Отцентрируйте вал и качалку.',
    'other_axis': 'Сдвинулась соседняя ось. Удерживайте два остальных сустава в нейтрали.',
    'travel': 'Нужен ход выбранного сустава на 8–20°. Проверьте также адреса трёх приводов.',
    'return': 'Верните все три сустава в исходную позу с точностью около 2°.',
}


def request(port, command, prefix):
    port.write((command+'\n').encode('ascii'))
    deadline = time.monotonic()+3
    while time.monotonic()<deadline:
        line = port.readline().decode('ascii', errors='replace').strip()
        if line.startswith('ERR ') or line.startswith(prefix):
            return line
    raise ValueError('Нет подтверждения команды '+command)


def calibration(line, prefix):
    fields = line.split()
    if fields[:3]!=prefix.split() or len(fields)!=9:
        raise ValueError('Ответ ESP32: '+line)
    numbers = [int(v) for v in fields[3:]]
    return [numbers[::2], numbers[1::2]]


def collect(port, record, prompt=input, say=print):
    leg = record['leg']
    ready = 'TEACH READY '+leg
    # END only releases our teaching session. A busy controller may already be walking.
    answer = request(port, 'TEACH BEGIN '+leg, 'TEACH READY ')
    if answer!=ready:
        raise ValueError('Не удалось начать: '+answer)
    try:
        for i in range(7):
            if i==0:
                instruction = 'Поставьте все три сустава в нейтраль CAD.'
            elif i%2:
                instruction = MOVES[i//2]+' на 8–20°. Два других сустава удерживайте в нейтрали.'
            else:
                instruction = 'Верните все три сустава в исходную нейтраль.'
            prefix = f'TEACH POSE {leg} {i} '
            while True:
                prompt(f'{i+1}/7. {instruction} Удерживайте и нажмите Enter. ')
                line = request(port, f'TEACH POSE {i}', 'TEACH POSE ')
                fault = line.split()
                if len(fault)==4 and fault[:2]==['ERR','teach'] and fault[2] in RETRY:
                    say(f'{fault[3]} · {RETRY[fault[2]]}')
                    continue
                if not line.startswith(prefix):
                    raise ValueError('Ответ ESP32: '+line)
                raw = [int(v) for v in line[len(prefix):].split()]
                if len(raw)!=3 or not all(0<=v<=4095 for v in raw):
                    raise ValueError('Повреждён ответ энкодеров.')
                record['poses'].append(raw)
                break
        zero = record['poses'][0]
        signs = [1 if record['poses'][2*j+1][j]>zero[j] else -1 for j in range(3)]
        say('Нейтрали '+str(zero)+' · направления '+str(signs))
        while True:
            prompt('Оставьте лапу в нейтрали. Enter сохраняет калибровку трёх суставов, Ctrl+C отменяет. ')
            record['end'] = 'save unconfirmed'
            line = request(port,'TEACH SAVE','TEACH SAVED ')
            if line.startswith('ERR teach '):
                record['end'] = 'incomplete'
                fields = line.split()
                if fields[2] in ('return','moving'):
                    say(f'{fields[-1]} · {RETRY[fields[2]]}')
                    continue
            values = calibration(line,'TEACH SAVED '+leg)
            break
        if values!=[zero,signs]:
            raise ValueError('Сохранённые значения отличаются от измерений.')
        record.update(zero=zero, signs=signs, end='saved')
    finally:
        if record['end']!='saved':
            port.write(b'TEACH END\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port')
    parser.add_argument('leg',type=str.upper,choices=LEGS)
    parser.add_argument('output',type=Path,nargs='?')
    parser.add_argument('--read',action='store_true',help='Прочитать действующие нейтрали и знаки')
    parser.add_argument('--shoulder',choices=('printed','metal'),default='printed')
    args = parser.parse_args()
    if args.read == (args.output is not None):
        parser.error('Для калибровки укажите новый файл JSON. Для чтения укажите только --read.')
    port = serial.Serial(port=None,baudrate=460800,timeout=.08,write_timeout=.5)
    port.dtr=False
    port.rts=False
    port.port=args.port
    record = dict(format='terrain-teach-1', source='serial', leg=args.leg, shoulder=args.shoulder,
                  utc=datetime.now(timezone.utc).isoformat(), poses=[], end='incomplete')
    out = args.output.open('x',encoding='utf-8') if args.output else None
    try:
        with port:
            time.sleep(1.8)
            port.reset_input_buffer()
            if args.read:
                z,s = calibration(request(port,'TEACH GET '+args.leg,'TEACH CURRENT '),'TEACH CURRENT '+args.leg)
                print(f'{args.leg} · нейтрали {z} · направления {s} (0 — ещё не задано)')
                return 0
            collect(port,record)
    except (OSError,ValueError,EOFError,KeyboardInterrupt) as err:
        record['error'] = str(err) or type(err).__name__
        print('Сеанс завершён. '+record['error'])
        if record['end']=='save unconfirmed':
            print('Проверьте сохранённые значения повторным запуском с --read.')
        return 1
    finally:
        if out:
            with out:
                json.dump(record,out,ensure_ascii=False,allow_nan=False)
    print(f'{args.leg} откалибрована. Запись для полигона: {args.output}')
    return 0


if __name__=='__main__':
    raise SystemExit(main())
