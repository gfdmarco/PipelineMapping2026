#!/usr/bin/env python3
"""relatorio_freios.py -- velocidade e aceleracao segundo a segundo, para a divisao de Freios.

Le um run do rodar_simulacao.sh (FSDS) e gera uma planilha .xlsx com:
  Leia-me            significado de cada coluna, unidades e convencao de sinal
  Dados por segundo  posicao na pista, trecho (reta/curva), velocidade e aceleracoes
                     (INS simulado x valor real do simulador)
  Frenagens          cada frenagem: onde, de que velocidade a que velocidade, desaceleracao
  Resumo por volta
  Mapa da pista      mapa com os trechos numerados e velocidade ao longo da volta

Precisa no run: bag/ com /imu/odometry, /imu/data e /gt/odom (o rodar_simulacao.sh ja grava)
e fsdsBridge.jsonl (cones reais, para achar a linha de largada).

Uso:
  pip install rosbags openpyxl scipy matplotlib     # uma vez
  python3 relatorio_freios.py ../../runs/<data_hora>
  python3 relatorio_freios.py ../../runs/<data_hora> -o freios.xlsx
"""
import json, math
from pathlib import Path
import numpy as np
from scipy.signal import savgol_filter
from scipy.ndimage import gaussian_filter1d

G0 = 9.80665
CURVE_R = 30.0      # raio <= 30 m na linha de referencia -> "Curva"
MIN_SEG = 6.0       # trechos menores que isso sao absorvidos pelo vizinho
BRAKE_A = -1.5      # m/s2: abaixo disso conta como frenagem
BRAKE_MIN_T = 0.3   # s


def _stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(bag_dir):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS2_HUMBLE)
    ins, imu, gt = [], [], []
    with AnyReader([Path(bag_dir)], default_typestore=ts) as r:
        con = [c for c in r.connections if c.topic in ('/imu/odometry', '/imu/data', '/gt/odom')]
        miss = {'/imu/odometry', '/imu/data', '/gt/odom'} - {c.topic for c in con}
        if miss:
            raise SystemExit(f"bag sem os topicos {sorted(miss)}")
        for c, _, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/imu/data':
                a = m.linear_acceleration
                imu.append((_stamp(m.header), a.x, a.y, a.z))
            else:
                p = m.pose.pose.position; v = m.twist.twist.linear
                row = (_stamp(m.header), p.x, p.y, _yaw(m.pose.pose.orientation), v.x, v.y)
                (ins if c.topic == '/imu/odometry' else gt).append(row)
    return np.array(ins), np.array(imu), np.array(gt)


def read_jsonl(run_dir):
    L = [json.loads(l) for l in open(Path(run_dir) / 'fsdsBridge.jsonl')]
    track = [e for e in L if e['ev'] == 'gt_track']
    cones = np.array(track[0]['cones']) if track else np.empty((0, 4))
    ref = [e for e in L if e['ev'] == 'referee']
    lap_times = ref[-1]['lap_times'] if ref else []
    doo = ref[-1].get('doo') if ref else None
    return cones, lap_times, doo


def gt_kinematics(gt):
    """GT a 10 Hz -> grade uniforma, velocidade e aceleracoes no corpo."""
    t0, t1 = gt[0, 0], gt[-1, 0]
    dt = 0.1
    t = np.arange(t0, t1, dt)
    x = np.interp(t, gt[:, 0], gt[:, 1]); y = np.interp(t, gt[:, 0], gt[:, 2])
    yaw = np.interp(t, gt[:, 0], np.unwrap(gt[:, 3]))
    W, P = 11, 3   # janela de 1,1 s
    vx = savgol_filter(x, W, P, deriv=1, delta=dt); vy = savgol_filter(y, W, P, deriv=1, delta=dt)
    ax = savgol_filter(x, W, P, deriv=2, delta=dt); ay = savgol_filter(y, W, P, deriv=2, delta=dt)
    c, s = np.cos(yaw), np.sin(yaw)
    return dict(t=t, x=x, y=y, yaw=yaw, v=np.hypot(vx, vy),
                along=c * ax + s * ay, alat=-s * ax + c * ay)


def ins_kinematics(ins, imu):
    return dict(t=ins[:, 0], v=np.hypot(ins[:, 4], ins[:, 5]),
                ti=imu[:, 0], along=imu[:, 1], alat=imu[:, 2])


def gate(cones):
    big = cones[cones[:, 2] == 2][:, :2] if len(cones) else np.empty((0, 2))
    if len(big) < 2:
        raise SystemExit("gt_track sem cones laranja grandes: nao da para achar a linha de largada")
    return big.mean(axis=0), big


def crossings(K, center):
    """Instantes em que o carro cruza a linha de largada/chegada."""
    p = np.c_[K['x'], K['y']] - center
    near = np.hypot(*p.T) < 6
    # normal da linha = direcao de movimento na primeira passagem
    i0 = np.argmax(near & (K['v'] > 0.5))
    n = np.array([math.cos(K['yaw'][i0]), math.sin(K['yaw'][i0])])
    sd = p @ n
    out = []
    for k in range(len(sd) - 1):
        if sd[k] < 0 <= sd[k + 1] and near[k]:
            f = -sd[k] / (sd[k + 1] - sd[k])
            out.append(K['t'][k] + f * (K['t'][k + 1] - K['t'][k]))
    return np.array(out)


def reference(K, cr):
    """Linha de referencia = trajetoria real da 1a volta completa, a cada 0,5 m."""
    m = (K['t'] >= cr[0]) & (K['t'] <= cr[1])
    P = np.c_[K['x'][m], K['y'][m]]
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    s = np.arange(0, d[-1], 0.5)
    rx = gaussian_filter1d(np.interp(s, d, P[:, 0]), 4, mode='wrap')
    ry = gaussian_filter1d(np.interp(s, d, P[:, 1]), 4, mode='wrap')
    th = np.unwrap(np.arctan2(np.gradient(ry), np.gradient(rx)))
    kap = gaussian_filter1d(np.gradient(th) / 0.5, 6, mode='wrap')
    # 0 = reta, +1 = curva a esquerda, -1 = curva a direita (S vira duas curvas)
    curve = np.where(np.abs(kap) >= 1 / CURVE_R, np.sign(kap), 0).astype(int)
    # trechos
    seg = []
    i = 0
    while i < len(s):
        j = i
        while j + 1 < len(s) and curve[j + 1] == curve[i]:
            j += 1
        seg.append([i, j, int(curve[i])])
        i = j + 1
    changed = True
    while changed and len(seg) > 1:
        changed = False
        for q, (a, b, c) in enumerate(seg):
            if (b - a + 1) * 0.5 < MIN_SEG:
                if q > 0:
                    seg[q - 1][1] = b
                else:
                    seg[1][0] = a
                del seg[q]
                changed = True
                break
        # junta vizinhos do mesmo tipo
        q = 0
        while q < len(seg) - 1:
            if seg[q][2] == seg[q + 1][2]:
                seg[q][1] = seg[q + 1][1]; del seg[q + 1]; changed = True
            else:
                q += 1
    labels = np.empty(len(s), dtype=object); kinds = np.empty(len(s), dtype=object)
    nr = nc = 0
    segs = []
    for a, b, c in seg:
        if c:
            nc += 1
            side = 'esq.' if c > 0 else 'dir.'
            name = f'Curva {nc} ({side})'
        else:
            nr += 1
            name = f'Reta {nr}'
        labels[a:b + 1] = name; kinds[a:b + 1] = 'Curva' if c else 'Reta'
        rmin = 1 / max(np.abs(kap[a:b + 1]).max(), 1e-4)
        segs.append(dict(nome=name, tipo='Curva' if c else 'Reta', ini=s[a], fim=s[b] + 0.5,
                         rmin=rmin if c else None, mid=(rx[(a + b) // 2], ry[(a + b) // 2])))
    return dict(s=s, x=rx, y=ry, kap=kap, label=labels, kind=kinds, segs=segs, length=s[-1] + 0.5)


def project(ref, x, y):
    d2 = (ref['x'][None, :] - np.atleast_1d(x)[:, None]) ** 2 + (ref['y'][None, :] - np.atleast_1d(y)[:, None]) ** 2
    return d2.argmin(axis=1)


def path_radius(K):
    """Raio da trajetoria real do carro (v / taxa de guinada)."""
    yr = savgol_filter(K['yaw'], 11, 2, deriv=1, delta=0.1)
    kap = yr / np.maximum(K['v'], 0.5)
    return kap


def build(run_dir):
    run_dir = Path(run_dir)
    ins, imu, gt = read_bag(run_dir / 'bag')
    cones, lap_times, doo = read_jsonl(run_dir)
    K = gt_kinematics(gt)
    I = ins_kinematics(ins, imu)
    center, big = gate(cones)
    cr = crossings(K, center)
    if len(cr) < 2:
        raise SystemExit("menos de uma volta completa no run")
    ref = reference(K, cr)
    K['kap'] = path_radius(K)
    T0 = min(K['t'][0], I['t'][0])

    def lap_of(t):
        n = np.searchsorted(cr, t, side='right')
        return n  # 0 = antes da largada, len(cr) = depois da ultima passagem

    rows = []
    nsec = int(math.floor(min(K['t'][-1], I['t'][-1]) - T0))
    for k in range(nsec):
        a, b = T0 + k, T0 + k + 1
        mg = (K['t'] >= a) & (K['t'] < b)
        mi = (I['t'] >= a) & (I['t'] < b); mm = (I['ti'] >= a) & (I['ti'] < b)
        if not mg.any() or not mi.any():
            continue
        tm = a + 0.5
        xm, ym = np.interp(tm, K['t'], K['x']), np.interp(tm, K['t'], K['y'])
        j = project(ref, xm, ym)[0]
        n = lap_of(tm)
        dist = float(ref['s'][j])
        if n == 0:
            volta, tvolta = 'Largada', None
            if dist > ref['length'] / 2:
                dist -= ref['length']   # negativo = metros antes da linha de largada
        elif n >= len(cr):
            volta, tvolta = 'Após chegada', tm - cr[-1]
        else:
            volta, tvolta = int(n), tm - cr[n - 1]
        kap = np.mean(K['kap'][mg]); vmean = np.mean(K['v'][mg])
        R = 1 / abs(kap) if abs(kap) > 1e-3 else None
        rows.append(dict(
            t=k, volta=volta, tvolta=tvolta,
            dist=dist, x=float(xm), y=float(ym),
            trecho=ref['label'][j], tipo=ref['kind'][j],
            raio=(R if (R is not None and R < 200 and vmean > 1.0) else None),
            v_ins=float(np.mean(I['v'][mi])), v_gt=float(vmean),
            al_ins=float(np.mean(I['along'][mm])), al_gt=float(np.mean(K['along'][mg])),
            at_ins=float(np.mean(I['alat'][mm])), at_gt=float(np.mean(K['alat'][mg])),
            pico=float(np.min(K['along'][mg]))))
    # frenagens (GT a 10 Hz)
    br = K['along'] < BRAKE_A
    ev = []
    i = 0
    while i < len(br):
        if br[i]:
            j = i
            while j + 1 < len(br) and (br[j + 1] or (j + 3 < len(br) and br[j + 2:j + 4].any())):
                j += 1
            while not br[j]:
                j -= 1
            if (j - i + 1) * 0.1 >= BRAKE_MIN_T:
                ev.append((i, j))
            i = j + 1
        else:
            i += 1
    brakes = []
    for i, j in ev:
        ti, tj = K['t'][i], K['t'][j]
        n = lap_of(ti)
        ji, jj = project(ref, K['x'][[i, j]], K['y'][[i, j]])
        # proxima curva a partir do fim da frenagem
        nxt = None
        for q in list(range(jj, len(ref['s']))) + list(range(0, jj)):
            if ref['kind'][q] == 'Curva':
                nxt = ref['label'][q]; break
        dist = float(np.sum(K['v'][i:j + 1]) * 0.1)
        brakes.append(dict(
            volta=('Largada' if n == 0 else 'Após chegada' if n >= len(cr) else int(n)),
            t_ini=ti - T0, dur=tj - ti + 0.1, trecho=ref['label'][ji], dist_ref=float(ref['s'][ji]),
            curva=(ref['label'][ji] if ref['kind'][ji] == 'Curva' else nxt),
            v0=float(K['v'][i]), v1=float(K['v'][j]), dist=dist,
            amed=float(np.mean(K['along'][i:j + 1])), apico=float(np.min(K['along'][i:j + 1]))))
    laps = []
    for n in range(1, len(cr)):
        m = (K['t'] >= cr[n - 1]) & (K['t'] < cr[n])
        mi = (I['t'] >= cr[n - 1]) & (I['t'] < cr[n])
        laps.append(dict(volta=n, tempo=cr[n] - cr[n - 1],
                         tempo_ref=(lap_times[n - 1] if n - 1 < len(lap_times) else None),
                         vmax=float(K['v'][m].max()), vmed=float(K['v'][m].mean()),
                         vmax_ins=float(I['v'][mi].max()),
                         amax=float(K['along'][m].max()), amin=float(K['along'][m].min()),
                         alat=float(np.abs(K['alat'][m]).max()),
                         dist=float(np.sum(K['v'][m]) * 0.1)))
    return dict(rows=rows, brakes=brakes, laps=laps, ref=ref, K=K, I=I, cones=cones,
                big=big, cr=cr - T0, doo=doo, run=run_dir.name, T0=T0)


# ---------------- planilha ----------------
import datetime as dt
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
from openpyxl.drawing.image import Image as XLImage
from openpyxl.formatting.rule import CellIsRule
from openpyxl.utils import get_column_letter

FONT = 'Arial'
F_GERAL = PatternFill('solid', fgColor='E7E6E6')
F_INS = PatternFill('solid', fgColor='DDEBF7')
F_REAL = PatternFill('solid', fgColor='E2EFDA')
F_FREIO = PatternFill('solid', fgColor='FCE4E4')
THIN = Side(style='thin', color='BFBFBF')
BOX = Border(left=THIN, right=THIN, top=THIN, bottom=THIN)


def f(bold=False, size=10, color='000000', italic=False):
    return Font(name=FONT, bold=bold, size=size, color=color, italic=italic)


# (titulo, unidade, fonte, significado, sinal, preenchimento, formato, largura)
COLS = [
    ('Tempo (s)', 's', 'Relógio do run',
     'Início do intervalo de 1 segundo a que a linha se refere (a linha resume de t até t+1 s). 0 = início da gravação.',
     '—', F_GERAL, '0', 9),
    ('Volta', '—', 'Linha de largada (cones laranja grandes) + posição real',
     '"Largada" = antes de cruzar a linha pela 1ª vez; 1, 2, 3… = número da volta; "Após chegada" = depois da última passagem pela linha.',
     '—', F_GERAL, '@', 12),
    ('Tempo na volta (s)', 's', 'Linha de largada',
     'Tempo desde que o carro cruzou a linha de largada nesta volta (meio do intervalo).', '—', F_GERAL, '0.0', 10),
    ('Distância na volta (m)', 'm', 'Posição real projetada na linha de referência',
     'Onde o carro está na pista, medido ao longo da pista a partir da linha de largada. O mesmo ponto da pista tem o mesmo valor em todas as voltas. Negativo = antes da linha (só na largada).',
     '—', F_GERAL, '0.0', 11),
    ('X na pista (m)', 'm', 'Posição real (simulador)',
     'Coordenada X no mapa da pista (meio do intervalo). Origem = ponto de partida do carro; X aponta para onde o carro estava virado na largada.',
     '—', F_GERAL, '0.0', 9),
    ('Y na pista (m)', 'm', 'Posição real (simulador)',
     'Coordenada Y no mapa da pista. Y positivo = à esquerda da direção inicial do carro.', '—', F_GERAL, '0.0', 9),
    ('Trecho', '—', 'Geometria da pista',
     'Nome do trecho da pista em que o carro está. Retas e curvas numeradas em ordem a partir da largada; (esq.)/(dir.) = sentido da curva. Ver a aba "Mapa da pista".',
     '—', F_GERAL, '@', 16),
    ('Reta ou curva', '—', 'Geometria da pista',
     '"Curva" quando o raio da pista nesse ponto é de até 30 m; "Reta" caso contrário.', '—', F_GERAL, '@', 9),
    ('Raio da trajetória (m)', 'm', 'Trajetória real do carro',
     'Raio do arco que o carro realmente descreveu nesse segundo (velocidade ÷ taxa de giro). Em branco quando o carro anda praticamente reto (raio > 200 m) ou quase parado.',
     '—', F_REAL, '0.0', 11),
    ('Velocidade INS (m/s)', 'm/s', 'Sensor INS simulado (SBG Ellipse2-D), tópico /imu/odometry',
     'Velocidade medida pelo sensor de navegação inercial, com o ruído e os erros que o sensor real teria. Média do segundo.',
     '≥ 0', F_INS, '0.00', 11),
    ('Velocidade real (m/s)', 'm/s', 'Simulador (valor exato), tópico /gt/odom',
     'Velocidade verdadeira do carro no simulador, sem erro de sensor. Média do segundo.', '≥ 0', F_REAL, '0.00', 11),
    ('Velocidade real (km/h)', 'km/h', 'Fórmula = Velocidade real (m/s) × 3,6',
     'A mesma velocidade real, convertida para km/h.', '≥ 0', F_REAL, '0.0', 11),
    ('Acel. longitudinal INS (m/s²)', 'm/s²', 'Acelerômetro do INS simulado, tópico /imu/data (eixo x)',
     'Aceleração na direção em que o carro aponta, medida pelo acelerômetro (com ruído de sensor). Média do segundo.',
     'Positivo = acelerando. NEGATIVO = FREANDO.', F_INS, '0.00', 12),
    ('Acel. longitudinal real (m/s²)', 'm/s²', 'Simulador (derivada da posição real)',
     'Aceleração verdadeira na direção em que o carro aponta. Média do segundo.',
     'Positivo = acelerando. NEGATIVO = FREANDO.', F_REAL, '0.00', 12),
    ('Acel. lateral INS (m/s²)', 'm/s²', 'Acelerômetro do INS simulado, tópico /imu/data (eixo y)',
     'Aceleração para os lados (centrípeta), medida pelo acelerômetro. Média do segundo.',
     'Positivo = para a esquerda (curva à esquerda). Negativo = para a direita.', F_INS, '0.00', 11),
    ('Acel. lateral real (m/s²)', 'm/s²', 'Simulador (derivada da posição real)',
     'Aceleração lateral verdadeira. Média do segundo.',
     'Positivo = para a esquerda. Negativo = para a direita.', F_REAL, '0.00', 11),
    ('Frenagem mais forte no segundo (m/s²)', 'm/s²', 'Simulador, a 10 Hz',
     'Menor aceleração longitudinal real dentro do segundo (amostras a cada 0,1 s). Mostra o pico de frenagem que a média esconde. Fundo vermelho quando passa de −1,5 m/s².',
     'Negativo = frenagem.', F_REAL, '0.00', 12),
]


def header(ws, row, titles, fills, widths=None, height=45):
    for c, (t, fl) in enumerate(zip(titles, fills), start=1):
        cell = ws.cell(row=row, column=c, value=t)
        cell.font = f(bold=True); cell.fill = fl; cell.border = BOX
        cell.alignment = Alignment(wrap_text=True, vertical='center', horizontal='center')
        if widths:
            ws.column_dimensions[get_column_letter(c)].width = widths[c - 1]
    ws.row_dimensions[row].height = height


def sheet_dados(wb, R):
    ws = wb.create_sheet('Dados por segundo')
    header(ws, 1, [c[0] for c in COLS], [c[5] for c in COLS], [c[7] for c in COLS], 58)
    keys = ['t', 'volta', 'tvolta', 'dist', 'x', 'y', 'trecho', 'tipo', 'raio', 'v_ins', 'v_gt', None,
            'al_ins', 'al_gt', 'at_ins', 'at_gt', 'pico']
    for i, r in enumerate(R['rows'], start=2):
        for c, k in enumerate(keys, start=1):
            cell = ws.cell(row=i, column=c)
            if k is None:
                cell.value = f'=K{i}*3.6'
            else:
                v = r[k]
                cell.value = (float(v) if isinstance(v, (float, np.floating)) else v)
            cell.font = f(); cell.number_format = COLS[c - 1][6]; cell.border = BOX
            if c in (2, 7, 8):
                cell.alignment = Alignment(horizontal='center')
    n = len(R['rows']) + 1
    ws.conditional_formatting.add(f'Q2:Q{n}', CellIsRule(operator='lessThan', formula=['-1.5'], fill=F_FREIO))
    ws.freeze_panes = 'B2'
    ws.auto_filter.ref = f'A1:Q{n}'
    return ws


def sheet_frenagens(wb, R):
    ws = wb.create_sheet('Frenagens')
    ws['A1'] = 'Frenagens detectadas'; ws['A1'].font = f(bold=True, size=12)
    ws['A2'] = ('Uma frenagem é um trecho em que a aceleração longitudinal REAL ficou abaixo de −1,5 m/s² '
                'por pelo menos 0,3 s (dados do simulador a 10 Hz). Valores negativos = frenagem, como no resto do arquivo.')
    ws['A2'].font = f(italic=True, color='52514E'); ws.merge_cells('A2:N2')
    ws['A2'].alignment = Alignment(wrap_text=True, vertical='top'); ws.row_dimensions[2].height = 30
    T = ['Nº', 'Volta', 'Início (s)', 'Duração (s)', 'Trecho onde começa', 'Distância na volta (m)',
         'Curva para a qual freia', 'Vel. no início (km/h)', 'Vel. no fim (km/h)', 'Velocidade perdida (km/h)',
         'Distância de frenagem (m)', 'Desaceleração média (m/s²)', 'Desaceleração máxima (m/s²)',
         'Desaceleração máxima (g)']
    W = [5, 12, 9, 9, 16, 11, 18, 11, 11, 11, 11, 13, 13, 12]
    header(ws, 4, T, [F_GERAL] * 7 + [F_REAL] * 7, W, 45)
    fmt = ['0', '@', '0.0', '0.0', '@', '0.0', '@', '0.0', '0.0', '0.0', '0.0', '0.00', '0.00', '0.00']
    if not R['brakes']:
        ws['A5'] = 'Nenhuma frenagem acima do limiar neste run.'; ws['A5'].font = f(italic=True)
    for i, b in enumerate(R['brakes'], start=5):
        vals = [i - 4, b['volta'], b['t_ini'], b['dur'], b['trecho'], b['dist_ref'], b['curva'],
                b['v0'] * 3.6, b['v1'] * 3.6, f'=H{i}-I{i}', b['dist'], b['amed'], b['apico'], f'=M{i}/9.80665']
        for c, v in enumerate(vals, start=1):
            cell = ws.cell(row=i, column=c, value=(float(v) if isinstance(v, (float, np.floating)) else v))
            cell.font = f(); cell.number_format = fmt[c - 1]; cell.border = BOX
            if c in (2, 5, 7):
                cell.alignment = Alignment(horizontal='center')
    ws.freeze_panes = 'A5'


def sheet_resumo(wb, R):
    ws = wb.create_sheet('Resumo por volta')
    ws['A1'] = 'Resumo por volta'; ws['A1'].font = f(bold=True, size=12)
    ws['A2'] = ('Calculado com os dados reais do simulador a 10 Hz (não com as médias por segundo), '
                'por isso os picos são maiores que os da aba "Dados por segundo".')
    ws['A2'].font = f(italic=True, color='52514E'); ws.merge_cells('A2:K2')
    ws['A2'].alignment = Alignment(wrap_text=True); ws.row_dimensions[2].height = 28
    T = ['Volta', 'Tempo de volta (s)', 'Tempo oficial do simulador (s)', 'Distância percorrida (m)',
         'Vel. média (km/h)', 'Vel. máxima real (km/h)', 'Vel. máxima INS (km/h)',
         'Aceleração máxima (m/s²)', 'Frenagem máxima (m/s²)', 'Frenagem máxima (g)', 'Acel. lateral máxima (m/s²)']
    W = [8, 11, 13, 12, 11, 12, 12, 12, 12, 11, 13]
    header(ws, 4, T, [F_GERAL] * 4 + [F_REAL, F_REAL, F_INS, F_REAL, F_REAL, F_REAL, F_REAL], W, 45)
    fmt = ['0', '0.00', '0.00', '0.0', '0.0', '0.0', '0.0', '0.00', '0.00', '0.00', '0.00']
    for i, l in enumerate(R['laps'], start=5):
        vals = [l['volta'], l['tempo'], l['tempo_ref'], l['dist'], l['vmed'] * 3.6, l['vmax'] * 3.6,
                l['vmax_ins'] * 3.6, l['amax'], l['amin'], f'=I{i}/9.80665', l['alat']]
        for c, v in enumerate(vals, start=1):
            cell = ws.cell(row=i, column=c, value=(float(v) if isinstance(v, (float, np.floating)) else v))
            cell.font = f(); cell.number_format = fmt[c - 1]; cell.border = BOX
    r = 5 + len(R['laps']) + 1
    ws.cell(row=r, column=1, value='"Tempo oficial" é o cronômetro do próprio FSDS; "Tempo de volta" é medido aqui pela passagem na linha. A diferença mostra a precisão da divisão em voltas.').font = f(italic=True, color='52514E')


def plot_map(R, path):
    ref = R['ref']; cones = R['cones']
    fig, ax = plt.subplots(figsize=(9, 7.5), dpi=130)
    if len(cones):
        for cls, col in ((0, '#2a78d6'), (1, '#eda100')):
            m = cones[:, 2] == cls
            ax.scatter(cones[m, 0], cones[m, 1], s=7, color=col, zorder=2,
                       label='Cone azul' if cls == 0 else 'Cone amarelo')
    ax.plot(ref['x'], ref['y'], color='#b5b4ae', lw=2, zorder=1)
    for s in ref['segs']:
        if s['tipo'] == 'Curva':
            m = (ref['s'] >= s['ini']) & (ref['s'] < s['fim'])
            ax.plot(ref['x'][m], ref['y'][m], color='#eb6834', lw=2.5, zorder=3)
    for s in ref['segs']:
        mx, my = s['mid']
        name = s['nome'].replace(' (esq.)', '').replace(' (dir.)', '')
        name = name.replace('Curva ', 'C').replace('Reta ', 'R')
        ax.annotate(name, (mx, my), fontsize=8, ha='center', va='center', color='#0b0b0b',
                    bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85), zorder=5)
    big = R['big']
    ax.scatter(big[:, 0], big[:, 1], s=30, color='#0b0b0b', marker='s', zorder=4, label='Linha de largada')
    ax.plot([], [], color='#eb6834', lw=2.5, label='Curva (C)')
    ax.plot([], [], color='#b5b4ae', lw=2, label='Reta (R)')
    ax.set_aspect('equal'); ax.grid(color='#e7e6e6', lw=0.6)
    ax.set_xlabel('X na pista (m)'); ax.set_ylabel('Y na pista (m)')
    ax.set_title('Mapa da pista: trechos usados na coluna "Trecho"', fontsize=11, loc='left')
    ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1), fontsize=8, frameon=False, markerscale=2.5)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    fig.tight_layout(); fig.savefig(path); plt.close(fig)


def plot_speed(R, path):
    K = R['K']; ref = R['ref']; cr = R['cr'] + R['T0']
    fig, ax = plt.subplots(figsize=(11, 4.2), dpi=130)
    for s in ref['segs']:
        if s['tipo'] == 'Curva':
            ax.axvspan(s['ini'], s['fim'], color='#f3f2ee', zorder=0)
            ax.text((s['ini'] + s['fim']) / 2, 0.98, s['nome'].split(' (')[0].replace('Curva ', 'C'),
                    transform=ax.get_xaxis_transform(), ha='center', va='top', fontsize=7, color='#52514e')
    cols = ['#2a78d6', '#eb6834', '#1baf7a', '#e87ba4', '#008300', '#6250d6', '#e34948', '#eda100']
    for n in range(1, len(cr)):
        m = (K['t'] >= cr[n - 1]) & (K['t'] < cr[n])
        j = project(ref, K['x'][m], K['y'][m])
        d = ref['s'][j]; v = K['v'][m] * 3.6
        o = np.argsort(d)
        ax.plot(d[o], v[o], lw=2, color=cols[(n - 1) % 8], label=f'Volta {n}')
    ax.set_xlabel('Distância na volta (m)'); ax.set_ylabel('Velocidade real (km/h)')
    ax.set_ylim(bottom=0); ax.set_xlim(0, ref['length'])
    ax.grid(axis='y', color='#e7e6e6', lw=0.6)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    ax.set_title('Velocidade real ao longo da volta (faixas cinza = curvas)', fontsize=11, loc='left')
    ax.legend(fontsize=8, frameon=False, ncol=4, loc='lower right')
    fig.tight_layout(); fig.savefig(path); plt.close(fig)


def sheet_mapa(wb, R, tmpdir):
    ws = wb.create_sheet('Mapa da pista')
    ws['A1'] = 'Mapa da pista e velocidade por volta'; ws['A1'].font = f(bold=True, size=12)
    p1, p2 = f'{tmpdir}/mapa.png', f'{tmpdir}/velocidade.png'
    plot_map(R, p1); plot_speed(R, p2)
    im1 = XLImage(p1); im1.width, im1.height = 760, 633; ws.add_image(im1, 'A3')
    im2 = XLImage(p2); im2.width, im2.height = 900, 344; ws.add_image(im2, 'A37')
    r = 56
    ws.cell(row=r, column=1, value='Trechos da pista').font = f(bold=True)
    header(ws, r + 1, ['Trecho', 'Tipo', 'Começa em (m)', 'Termina em (m)', 'Raio mínimo da pista (m)'],
           [F_GERAL] * 5, None, 30)
    for c, w in enumerate([16, 9, 12, 12, 14], start=1):
        ws.column_dimensions[get_column_letter(c)].width = w
    for i, s in enumerate(R['ref']['segs'], start=r + 2):
        for c, v in enumerate([s['nome'], s['tipo'], s['ini'], s['fim'], s['rmin']], start=1):
            cell = ws.cell(row=i, column=c, value=(float(v) if isinstance(v, (float, np.floating)) else v))
            cell.font = f(); cell.border = BOX; cell.number_format = '0.0' if c > 2 else '@'


def sheet_leiame(wb, R):
    ws = wb.active; ws.title = 'Leia-me'
    ws.column_dimensions['A'].width = 30; ws.column_dimensions['B'].width = 9
    ws.column_dimensions['C'].width = 34; ws.column_dimensions['D'].width = 62; ws.column_dimensions['E'].width = 34
    ws['A1'] = 'Velocidade e aceleração ponto a ponto: carro autônomo no simulador FSDS'
    ws['A1'].font = f(bold=True, size=14)
    laps = R['laps']
    info = [
        ('Origem', 'Divisão Driverless (Mapeamento), Unicamp E-Racing'),
        ('Run', f"{R['run']} (pasta runs/{R['run']} do mapping_cartographer)"),
        ('Ambiente', 'Simulador FSDS, carro dirigindo sozinho (pipeline autônomo)'),
        ('Voltas completas', f"{len(laps)}  |  tempos: " + ', '.join(f"{l['tempo']:.1f} s" for l in laps)),
        ('Gerado em', dt.datetime.now().strftime('%d/%m/%Y %H:%M')),
    ]
    for i, (k, v) in enumerate(info, start=3):
        ws.cell(row=i, column=1, value=k).font = f(bold=True)
        ws.cell(row=i, column=2, value=v).font = f()
    r = 3 + len(info) + 1
    ws.cell(row=r, column=1, value='Como ler').font = f(bold=True, size=12)
    texto = [
        'Cada linha da aba "Dados por segundo" resume 1 segundo de corrida: onde o carro estava na pista, a velocidade e as acelerações.',
        'Há duas fontes para cada grandeza: o INS (fundo AZUL), que é o sensor que o carro real usa, simulado com os erros dele; e o valor REAL do simulador (fundo VERDE), exato. A diferença entre as duas mostra o erro de medição esperado no carro.',
        'Sinal das acelerações, em todo o arquivo: longitudinal NEGATIVA = FRENAGEM, positiva = acelerando; lateral positiva = para a esquerda. 1 g = 9,81 m/s².',
        'Velocidades e acelerações são médias do segundo, que suavizam picos curtos. O pico de frenagem dentro de cada segundo está na última coluna; as frenagens completas estão na aba "Frenagens".',
        'Os nomes dos trechos (Reta 1, Curva 3 (dir.)…) estão no mapa da aba "Mapa da pista".',
    ]
    for i, t in enumerate(texto, start=r + 1):
        ws.cell(row=i, column=1, value='•  ' + t).font = f()
        ws.merge_cells(start_row=i, start_column=1, end_row=i, end_column=5)
        ws.cell(row=i, column=1).alignment = Alignment(wrap_text=True, vertical='top')
        ws.row_dimensions[i].height = 30
    r = r + len(texto) + 2
    ws.cell(row=r, column=1, value='O que significa cada coluna da aba "Dados por segundo"').font = f(bold=True, size=12)
    header(ws, r + 1, ['Coluna', 'Unidade', 'De onde vem', 'O que significa', 'Convenção de sinal'], [F_GERAL] * 5, None, 22)
    for i, c in enumerate(COLS, start=r + 2):
        vals = [f'{get_column_letter(i - r - 1)}  {c[0]}', c[1], c[2], c[3], c[4]]
        for j, v in enumerate(vals, start=1):
            cell = ws.cell(row=i, column=j, value=v)
            cell.font = f(bold=(j == 1)); cell.border = BOX
            cell.alignment = Alignment(wrap_text=True, vertical='top')
            if j == 1:
                cell.fill = c[5]
        ws.row_dimensions[i].height = max(30, 15 * (len(c[3]) // 60 + 1))
    r = r + 2 + len(COLS) + 1
    ws.cell(row=r, column=1, value='Cuidados ao usar estes números').font = f(bold=True, size=12)
    cuid = [
        'São dados de SIMULAÇÃO. O carro do FSDS não é o nosso carro: massa, pneus e freio são do modelo do simulador. Use como ordem de grandeza do que o piloto autônomo pede, não como medida do carro real.',
        'Os valores dependem de como o software de controle estava ajustado neste run (velocidade alvo e agressividade). Um ajuste diferente muda as frenagens.',
        'O acelerômetro do INS mede também uma pequena parte da gravidade quando o carro inclina (rolagem/arfagem); no plano do simulador isso é desprezível.',
        '"Curva" = raio da pista de até 30 m. A coluna "Raio da trajetória" permite usar outro critério.',
    ]
    for i, t in enumerate(cuid, start=r + 1):
        ws.cell(row=i, column=1, value='•  ' + t).font = f()
        ws.merge_cells(start_row=i, start_column=1, end_row=i, end_column=5)
        ws.cell(row=i, column=1).alignment = Alignment(wrap_text=True, vertical='top')
        ws.row_dimensions[i].height = 30


def _print_setup(wb):
    for ws in wb.worksheets:
        ws.page_setup.orientation = 'landscape'
        ws.sheet_properties.pageSetUpPr.fitToPage = True
        ws.page_setup.fitToWidth = 1
        ws.page_setup.fitToHeight = 0


def write(R, out, tmpdir):
    wb = Workbook()
    sheet_leiame(wb, R)
    sheet_dados(wb, R)
    sheet_frenagens(wb, R)
    sheet_resumo(wb, R)
    sheet_mapa(wb, R, tmpdir)
    _print_setup(wb)
    wb.save(out)


def main():
    import argparse, tempfile
    from pathlib import Path
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('-o', '--out', default=None)
    a = ap.parse_args()
    run = Path(a.run_dir).expanduser()
    out = a.out or str(run / f'relatorio_freios_{run.name}.xlsx')
    R = build(run)
    with tempfile.TemporaryDirectory() as td:
        write(R, out, td)
    print(f"{len(R['laps'])} voltas, {len(R['rows'])} linhas, {len(R['brakes'])} frenagens -> {out}")


if __name__ == '__main__':
    main()
