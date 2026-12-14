"""
ADXL345 실시간 그래프 + CSV 저장 (Basys3 adxl_logger_top 용)

설치:   pip install pyserial matplotlib numpy
실시간: python adxl_plot.py              (포트 자동 선택, 창을 닫으면 CSV 저장)
        python adxl_plot.py COM5         (포트 직접 지정)
분석:   python adxl_plot.py --csv adxl_log_20261106_153000.csv

보드가 보내는 한 줄:  SSSS,RRRR,FFFF,CC,F   (16진수, 100 Hz)
"""
import sys, time, threading, csv, collections, datetime
import numpy as np

FS = 100                 # 샘플/초
LSB_G = 0.0039           # 1 LSB = 3.9 mg
G = 9.81
WINDOW_S = 10            # 실시간 그래프에 보일 시간(초)

def s16(x):
    return x - 0x10000 if x >= 0x8000 else x

def parse(line):
    p = line.strip().split(',')
    if len(p) != 5:
        return None
    try:
        seq = int(p[0], 16); raw = s16(int(p[1], 16)); flt = s16(int(p[2], 16))
        cnt = int(p[3], 16); f = int(p[4], 16)
    except ValueError:
        return None
    return dict(seq=seq, raw=raw, flt=flt, count=cnt,
                calibrating=(f >> 3) & 1, resting=(f >> 2) & 1, up=(f >> 1) & 1)

def motion_accel(flt, base):
    """정지값(1 g)을 빼고, 위쪽을 + 로 맞춘 운동 가속도 [m/s^2]"""
    sign = 1 if base >= 0 else -1
    return sign * (np.asarray(flt, float) - base) * LSB_G * G

def integrate(acc, resting):
    """참고용 단순 적분: 속도[m/s], 높이[cm]. 정지(resting=1)에서 속도를 0으로 리셋"""
    v = np.zeros(len(acc)); h = np.zeros(len(acc))
    for i in range(1, len(acc)):
        v[i] = 0.0 if resting[i] else v[i-1] + acc[i] / FS
        h[i] = h[i-1] + v[i] / FS
    return v, h * 100

# ---------------------------------------------------------------- 분석 모드
def analyze(path):
    import matplotlib.pyplot as plt
    rows = list(csv.DictReader(open(path, encoding='utf-8')))
    t = np.array([float(r['t']) for r in rows]); flt = np.array([int(r['z_flt']) for r in rows])
    raw = np.array([int(r['z_raw']) for r in rows]); cnt = np.array([int(r['count']) for r in rows])
    rest = np.array([int(r['resting']) for r in rows]); up = np.array([int(r['up']) for r in rows])
    cal = np.array([int(r['calibrating']) for r in rows])
    still = (cal == 0)
    base = np.mean(flt[still][:100]) if still.any() else np.mean(flt[:100])
    acc = motion_accel(flt, base); v, h = integrate(acc, rest)
    print(f'샘플 {len(t)}개, {t[-1]:.1f}초, 기준값 {base:.1f} LSB, 최종 횟수 {cnt[-1]}')
    print(f'운동 가속도  최대 {acc.max():+.2f}  최소 {acc.min():+.2f} m/s^2   (정지 중 표준편차 {acc[rest==1].std() if rest.any() else float("nan"):.3f})')
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(12, 9))
    ax[0].plot(t, raw, lw=.6, label='z_raw'); ax[0].plot(t, flt, lw=1, label='z_filtered'); ax[0].set_ylabel('LSB'); ax[0].legend(loc='upper right')
    ax[1].plot(t, acc, lw=1); ax[1].axhline(0, c='k', lw=.5); ax[1].set_ylabel('운동 가속도\n[m/s²] (위 +)')
    ax[2].plot(t, h, lw=1, label='높이(참고, 단순 적분)'); ax[2].set_ylabel('cm'); ax[2].legend(loc='upper right')
    ax[3].step(t, cnt, where='post', label='count'); ax[3].fill_between(t, 0, up * cnt.max(initial=1), step='post', alpha=.2, label='상승 상태(LD10)')
    ax[3].fill_between(t, 0, rest * cnt.max(initial=1) * .5, step='post', alpha=.2, label='정지(LD9)'); ax[3].legend(loc='upper left'); ax[3].set_xlabel('시간 [s]')
    for a in ax: a.grid(alpha=.3)
    plt.tight_layout(); plt.show()

# ---------------------------------------------------------------- 실시간 모드
def pick_port():
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        print('  ', p.device, '-', p.description)
    for p in ports:
        d = (p.description + ' ' + (p.manufacturer or '')).lower()
        if 'usb serial' in d or 'ftdi' in d or 'digilent' in d:
            return p.device
    return ports[-1].device if ports else None

def live(port):
    import serial
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    plt.rcParams['font.family'] = ['Malgun Gothic', 'AppleGothic', 'NanumGothic', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False

    ser = serial.Serial(port, 115200, timeout=0.2)
    rows = []; lock = threading.Lock(); stop = threading.Event(); state = dict(lost=0, last=None)

    def reader():
        buf = b''
        while not stop.is_set():
            buf += ser.read(256)
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                r = parse(line.decode('ascii', 'ignore'))
                if r is None:
                    continue
                if state['last'] is not None and r['seq'] != (state['last'] + 1) & 0xFFFF:
                    state['lost'] += (r['seq'] - state['last'] - 1) & 0xFFFF
                state['last'] = r['seq']
                with lock:
                    r['t'] = len(rows) / FS
                    rows.append(r)
    threading.Thread(target=reader, daemon=True).start()

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(11, 7))
    l_raw, = ax[0].plot([], [], lw=.6, label='z_raw'); l_flt, = ax[0].plot([], [], lw=1, label='z_filtered')
    ax[0].set_ylabel('Z [LSB]'); ax[0].legend(loc='upper left')
    l_acc, = ax[1].plot([], [], lw=1); ax[1].axhline(0, c='k', lw=.5); ax[1].set_ylabel('운동 가속도 [m/s²]\n(위 +)')
    l_cnt, = ax[2].step([], [], where='post', label='count'); l_up, = ax[2].step([], [], where='post', label='상승(LD10)')
    l_rs, = ax[2].step([], [], where='post', label='정지(LD9)'); ax[2].set_ylabel('횟수 / 상태'); ax[2].legend(loc='upper left')
    ax[2].set_xlabel('시간 [s]'); txt = ax[0].set_title('')
    for a in ax: a.grid(alpha=.3)

    def update(_):
        with lock:
            data = rows[-WINDOW_S * FS:]; n = len(rows)
            base_rows = [r for r in rows if not r['calibrating']][:100]
        if len(data) < 2:
            return
        t = np.array([r['t'] for r in data]); flt = np.array([r['flt'] for r in data])
        base = np.mean([r['flt'] for r in base_rows]) if base_rows else flt[0]
        l_raw.set_data(t, [r['raw'] for r in data]); l_flt.set_data(t, flt)
        acc = motion_accel(flt, base); l_acc.set_data(t, acc)
        cnt = np.array([r['count'] for r in data]); top = max(1, cnt.max())
        l_cnt.set_data(t, cnt); l_up.set_data(t, np.array([r['up'] for r in data]) * top * .9)
        l_rs.set_data(t, np.array([r['resting'] for r in data]) * top * .5)
        for a in ax:
            a.set_xlim(t[0], max(t[-1], t[0] + 1))
        ax[0].set_ylim(min(np.min([r['raw'] for r in data]), flt.min()) - 10, max(np.max([r['raw'] for r in data]), flt.max()) + 10)
        lim = max(1.0, np.abs(acc).max() * 1.2); ax[1].set_ylim(-lim, lim); ax[2].set_ylim(-0.5, top + 0.5)
        txt.set_text(f'{port}  샘플 {n}  끊김 {state["lost"]}  기준 {base:.0f} LSB  횟수 {cnt[-1]}')

    ani = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop.set(); time.sleep(0.3); ser.close()
        name = datetime.datetime.now().strftime('adxl_log_%Y%m%d_%H%M%S.csv')
        with lock, open(name, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f); w.writerow(['seq', 't', 'z_raw', 'z_flt', 'count', 'calibrating', 'resting', 'up'])
            for r in rows:
                w.writerow([r['seq'], f"{r['t']:.2f}", r['raw'], r['flt'], r['count'], r['calibrating'], r['resting'], r['up']])
        print(f'저장: {name}  ({len(rows)} 샘플, 끊김 {state["lost"]})')

if __name__ == '__main__':
    if len(sys.argv) >= 3 and sys.argv[1] == '--csv':
        import matplotlib.pyplot as plt
        plt.rcParams['font.family'] = ['Malgun Gothic', 'AppleGothic', 'NanumGothic', 'DejaVu Sans']
        plt.rcParams['axes.unicode_minus'] = False
        analyze(sys.argv[2])
    else:
        port = sys.argv[1] if len(sys.argv) >= 2 else None
        if port is None:
            print('사용 가능한 포트:'); port = pick_port()
        if port is None:
            sys.exit('포트를 찾지 못했습니다. 보드 USB 연결과 전원을 확인하세요.')
        print('연결:', port); live(port)
