"""OF05 DL16 captures, Python >=3.9 + NumPy >=1.20. See README.md."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
import numpy as np

# Only the six identified, unchanged non-RLE files are supported.
SHA = {
    'L': 'd14645032db06bc5dbcca0c029ad2b3b68d9ccd920a1a53476e979fdd5cf8ff4',
    'F': '40ae881d5f3b15b7ef4404712cbdf9a1a5007026df075f43f90fc1a5874ee5d3',
    'R': '55e7f4f829ca18362fcf6130ed1c3db19987a7e16dd8eb680f243092a6918970',
    'S': '2dea72d22e38290fdb763d58baca888c738d5c55b12b86299eac7fafb76781e8',
    'T': '2e9413edaf9df84f93b64340fb3d784eccce037e6f1baf11b38b670ce3c390cc',
    'V': '2c5bdfdd2982e482f97888afb981930c30974789e4df65f899c59b082d483ec7',
}
LABEL = dict(L='主灯', F='风扇', R='继电器与蜂鸣', S='场景分时联动', T='定时预警', V='语音 SPI')
NORMAL = ('主灯 PWM', '风扇 PWM', 'AIN1', 'AIN2', '继电器控制', '蜂鸣控制')
VOICE = ('CS#', 'SCK', 'MOSI', 'MISO', 'RST#', 'IRQ#')
WINDOWS = {
    'L': [(0, '高档', 1500, 1600), (0, '中档', 2950, 3050),
          (0, '低档', 4750, 4850), (0, '关闭', 6500, 6600)],
    'F': [(1, '低档1', 1950, 2050), (1, '高档', 4950, 5050),
          (1, '低档2', 7950, 8050), (1, '停机', 9350, 9450)],
    'S': [(1, '联动低档', 650, 750)],
}

def require(ok, what):
    if not ok:
        raise ValueError(what)

def load(path):
    """Return D0...D5 as pairs (initial level, indexes of changed samples)."""
    with ZipFile(path) as z:
        require(z.testzip() is None, "ZIP CRC mismatch")
        ini = dict(s.split('=', 1) for s in z.read('channel.ini').decode().splitlines() if '=' in s)
        settings = dict(s.split('=', 1) for s in z.read('set.ini').decode().splitlines() if '=' in s)
        options = json.loads(settings['settingData'])
        require(not options['RLE'], 'RLE is unsupported')
        freq = int(ini['SamplingFrequency']) * 1000
        length = int(ini['SamplingDepth'])
        trigger = int(ini['TriggerSamplingDepth'])
        channels = []
        size = 1 << 20  # bytes per block
        require(length <= 100_000_000, 'unsupported capture length')
        for ch in range(6):
            header = z.read(f'{ch}/channel.ini').decode().splitlines()
            start, end = map(int, header[1:3])
            require(0 <= start <= end - length, "invalid sample window")
            fixed, levels = map(int, header[5].split(','))
            blocks = []
            for j in range((start + length + 8*size - 1) // (8*size)):
                if fixed & (1 << j):
                    data = np.full(size, 255 if levels & (1 << j) else 0, dtype=np.uint8)
                else:
                    data = np.frombuffer(z.read(f'{ch}/0-{j}.bin'), np.uint8)
                require(len(data) == size, 'bad block size')
                blocks.append(data)
            # Discard alignment samples at the start and tail bytes beyond SamplingDepth.
            bits = np.unpackbits(np.concatenate(blocks), bitorder='little')[start:start+length]
            require(bits.size == length, 'truncated signal')
            edges = np.flatnonzero(bits[1:] != bits[:-1]) + 1
            channels.append((int(bits[0]), edges))
        return freq, length, trigger, options['thresholdLevel'], channels

def find_inputs(source):
    inputs = {}
    for path in source.glob('*.atkdl'):
        if path.stat().st_size > 1_000_000:
            continue
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        for key, val in SHA.items():
            if digest == val:
                inputs[key] = path
    require(inputs.keys() == SHA.keys(), f'Missing or changed files: {set(SHA)-set(inputs)}')
    return inputs

def pwm(code, ch, label, start, stop, data, frequency):
    init, edges = data[ch]
    require(init == 0, 'unexpected initial PWM')
    a, b = start*frequency//1000, stop*frequency//1000
    r, f = edges[::2], edges[1::2]
    idx = np.flatnonzero((r[:-1] >= a) & (r[1:] <= b))
    row = [code, 'D'+str(ch), label, start, stop, len(idx)]
    if not len(idx):
        require(np.searchsorted(edges, a) == np.searchsorted(edges, b), 'not a static window')
        value = np.searchsorted(edges, a) % 2
        return row + ['', '', '', '', '', '', int(100*value), '恒高' if value else '恒低']
    p = np.diff(r)[idx]
    width = f[idx]-r[idx]
    period = np.median(p)
    high = np.median(width)
    return row + [f'{period*1e6/frequency:.1f}', f'{high*1e6/frequency:.1f}',
                  f'{frequency/period/1000:.2f}', f'{100*high/period:.2f}',
                  f'{p.min()*1e6/frequency:.1f}', f'{p.max()*1e6/frequency:.1f}',
                  f'{100*width.sum()/p.sum():.3f}', 'PWM']

def decode(data, frequency):
    """Idle-high SCK. Read one bit on each falling edge with CS# asserted."""
    require([v for v, _ in data] == [1, 1, 0, 0, 1, 1], 'unexpected SPI start')
    cs, clk, mo, mi, _, irq = [e for _, e in data]
    require(len(irq) == 2, 'expected one IRQ')
    sample = clk[::2]
    sample = sample[(sample >= irq[0]) & (sample < irq[1])]
    require(len(sample) == 144, 'expected six register reads')
    require(np.all(np.searchsorted(cs, sample, side='right') % 2), 'CS# inactive at strobe')
    frames = sample.reshape(-1, 24)
    delta = np.diff(frames, axis=1)
    require(np.all(delta == 20), 'irregular clock during IRQ')
    decoded = []
    for signal in (mo, mi):
        require(not np.isin(sample, signal).any(), 'ambiguous sample')
        bits = (np.searchsorted(signal, sample, side='right') % 2).astype(np.uint8)
        decoded.append(np.packbits(bits, bitorder='big').reshape(-1, 3))
    rows = []
    for seq, (clock, out, back) in enumerate(zip(frames, *decoded), 1):
        require(out[0] == 5 and out[2] == 0, 'not a read')
        rows.append([seq, int(clock[0]), f'{clock[0]/frequency:.7f}', f'{clock[-1]/frequency:.7f}',
                     bytes(out).hex(' ').upper(), bytes(back).hex(' ').upper(),
                     f'0x{out[1]:02X}', f'0x{back[-1]:02X}', int(back[-1]), len(clock),
                     frequency / np.median(np.diff(clock)) / 1000])
    return rows

def write_csv(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as fp:
        csv.writer(fp).writerows(rows)

def save_edges(path, signals):
    with ZipFile(path, 'w', compression=ZIP_DEFLATED, compresslevel=7) as z:
        for ch, (v, e) in enumerate(signals):
            rows = ['sample_index,level', '0,'+str(v)]
            rows += [f'{t},{v^(i&1)}' for i, t in enumerate(e.tolist(), 1)]
            z.writestr(f'D{ch}.csv', '\n'.join(rows)+'\n')

def run(source, target, save):
    inputs = find_inputs(source)
    target.mkdir(parents=True, exist_ok=True)
    meta = [['编号','采集内容','采样率_Hz','每通道样点数','记录时长_s','触发样点','保存设置阈值_V','SHA256']]
    channels = [['编号','通道','信号','初值','翻转数','首个翻转_s','最后翻转_s','末值']]
    pulses = [['编号','通道','信号','脉冲序号','起点样点','终点样点','起点_s','终点_s','脉宽_ms','有效电平']]
    stats = [['编号','通道','状态','窗口起点_ms','窗口终点_ms','完整周期数','周期中位_us','高宽中位_us',
              '中位周期换算_kHz','中位宽度比_%','最短周期_us','最长周期_us','高宽总和与周期总和之比_%','输出']]
    timing = [['编号','观测区间','起点样点','终点样点','起点_s','终点_s','间隔_ms']]
    reads = [['序号','首下降沿样点','首下降沿_s','末下降沿_s','MOSI_hex','MISO_hex',
              '寄存器_hex','返回值_hex','返回值_十进制','下降沿数','时钟_kHz']]
    for code in SHA:
        fs, count, trigger, voltage, signals = load(inputs[code])
        def ts(point):
            return f'{point/fs:.7f}'
        def ms(a, b):
            return f'{(b-a)*1000/fs:.4f}'
        def interval(name, a, b):
            timing.append([code, name, int(a), int(b), ts(a), ts(b), ms(a, b)])
        def pulse(ch, active):
            start, e = signals[ch]
            require(start != active and len(e) % 2 == 0, 'expected full pulses')
            for i, (a, b) in enumerate(e.reshape(-1, 2), 1):
                pulses.append([code, 'D'+str(ch), names[ch], i, a, b, ts(a), ts(b), ms(a, b), active])
        names = VOICE if code == 'V' else NORMAL
        meta.append([code, LABEL[code], fs, count, count/fs, trigger, voltage, SHA[code]])
        for i,(v,e) in enumerate(signals):
            channels.append([code,'D'+str(i),names[i],v,len(e),ts(e[0]) if e.size else '',
                             ts(e[-1]) if e.size else '',v ^ (len(e)%2)])
        for window in WINDOWS.get(code, []):
            stats.append(pwm(code, *window, signals, fs))
        light, motor, direction, reverse, relay, alert = [e for _, e in signals]
        if code == 'V':
            reads.extend(decode(signals, fs))
            pulse(5, 0)
            interval('IRQ# 低电平', alert[0], alert[1])
        else:
            pulse(5, 1)
        if code == 'L':
            interval('主灯高档连续高电平', light[0], light[1])
        if code == 'R':
            pulse(4, 1)
            require(np.array_equal(relay, alert[::2]), 'relay and beep edges differ')
        if code == 'S':
            interval('主灯下降至风扇 PWM 首上升', light[0], motor[0])
            interval('风扇 PWM 首上升至继电器下降', motor[0], relay[0])
            interval('主灯下降至继电器下降', light[0], relay[0])
        if code == 'T':
            interval('预警开始至主灯下降', alert[0], light[0])
            interval('主灯下降至第二次提示开始', light[0], alert[2])
            interval('两次提示起点间隔', alert[0], alert[2])
        if code in ('F', 'S'):
            require(direction[0] == motor[0] and not len(reverse), 'unexpected startup')
            stable = direction[-2] if code == 'F' else direction[-1]
            interval('AIN1 首次上升至最后一次上升', direction[0], stable)
            interval('AIN1 最后高段至停机或采集结束', stable, direction[-1] if code == 'F' else count)
            if code == 'F':
                j = int(np.diff(motor).argmax())
                require(j % 2 == 0, 'unexpected fan sustained high')
                interval('风扇高档连续高电平', motor[j], motor[j+1])
        if save:
            save_edges(target/(code+'-edges.zip'), signals)
    for name, content in [('captures',meta),('channels',channels),('pulses',pulses),
                          ('pwm',stats),('timing',timing),('spi',reads)]:
        write_csv(target/(name+'.csv'), content)
        print(name, len(content)-1)

if __name__ == '__main__':
    home = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', nargs='?', type=Path, default=home.parent/'RAW')
    parser.add_argument('target', nargs='?', type=Path, default=home/'recheck')
    parser.add_argument('--edges', action='store_true', help='also create six ZIPs of per-channel edges')
    args = parser.parse_args()
    run(args.source, args.target, args.edges)
