import numpy as np
import matplotlib.pyplot as plt

NAME = "/Users/user/VSCODE/SDR/dev/build/rxdata.pcm" 
SPS = 10 # отсчетов на символ
MTU = 1920 # размер буфера

CHUNK = MTU # комплексных отсчетов одного буфера в файле (без заголовка)

START_BUF = 5500 # с какого буфера брать участок для scatter и созвездий
NUM_BUF = 20 # сколько буферов брать (по всему файлу созвездия сливаются из-за дрейфа тактов)
BLOOP = 0.05 # нормированная полоса петли синхронизации
ZETA = 3.0 # коэффициент затухания (1 - критическое)
GD = 1.0 # усиление детектора ошибки

d = np.fromfile(NAME, dtype="<i2")
d = d[: len(d) // 2 * 2]
i_all, q_all = d[0::2].astype(float), d[1::2].astype(float)

n_buffers = len(i_all) // CHUNK
print(f"Файл: {NAME}")
print(f"Отсчетов: {len(i_all)}, буферов: {n_buffers}, макс |I| = {np.abs(i_all).max():.0f}, макс |Q| = {np.abs(q_all).max():.0f}")
print("Модуляция:", "BPSK (Q = 0)" if np.abs(q_all).max() == 0 else "QPSK (Q != 0)")

# весь файл целиком, обрезаем только неполный буфер в конце
i = i_all[:n_buffers * CHUNK]
q = q_all[:n_buffers * CHUNK]

# участок для scatter и созвездий (кратен 10 отсчетам, сетка символов не сбивается)
a = min(START_BUF, max(n_buffers - NUM_BUF, 0)) * CHUNK
b = a + NUM_BUF * CHUNK

# свертка приемника(10 ед)
h = np.ones(SPS)
i_f = np.convolve(i, h)[:len(i)] / h.sum()
q_f = np.convolve(q, h)[:len(q)] / h.sum()

# символьная синхронизация (по участку, на всем файле смещение уплывает)
mag = np.hypot(i_f[a:b], q_f[a:b])
off = max(range(SPS), key=lambda k: mag[k::SPS].mean())
print(f"Смещение границ символов: {off} из {SPS}")
idx = np.arange((b - a) // SPS) * SPS + off
n_sym = len(idx)
sym_i, sym_q = i_f[a:b][idx], q_f[a:b][idx]

fig = plt.figure(figsize=(12, 9), layout="constrained")
gs = fig.add_gridspec(2, 2, height_ratios=[1.3, 1.6])
ax1 = fig.add_subplot(gs[0, :]) # сигнал по времени
ax2 = fig.add_subplot(gs[1, 0]) # scatter всех отсчетов
ax3 = fig.add_subplot(gs[1, 1]) # созвездие (по одному отсчету на символ)

amp = max(np.abs(i).max(), np.abs(q).max(), 1)
lim = amp * 1.5

#сигнал по времени (весь файл)
x = np.arange(len(i))
ax1.plot(x, i, color="blue", lw=0.4, label="I")
ax1.plot(x, q, color="red", lw=0.4, label="Q")
ax1.set_ylim(-amp * 1.3, amp * 1.3)
ax1.set_xlim(0, len(i))
ax1.set_title(f"Сигнал: весь файл ({n_buffers} буферов, {len(i)} отсчетов)")
ax1.set_xlabel("отсчет")
ax1.set_ylabel("амплитуда")
ax1.grid(True, alpha=0.3)
ax1.legend(loc="upper right")

def setup_iq(ax, title):
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect("equal")
    ax.axhline(0, color="black", lw=0.8)
    ax.axvline(0, color="black", lw=0.8)
    ax.set_title(title)
    ax.set_xlabel("I")
    ax.set_ylabel("Q")
    ax.grid(True, alpha=0.3)

#plt.scatter(real, imag)
ax2.scatter(i[a:b], q[a:b], s=1, alpha=0.05, color="blue", rasterized=True)
setup_iq(ax2, f"scatter(real, imag): буферы {a // CHUNK}..{b // CHUNK} ({b - a})")

#созвездие: один отсчет после свертки на каждый символ
ax3.scatter(sym_i, sym_q, s=2, alpha=0.1, color="green", rasterized=True)
setup_iq(ax3, f"Созвездие после свертки: по символам ({n_sym}), смещение {off}")

#отдельное окно: SPS созвездий, в k-м берем каждый SPS-й отсчет после свертки, начиная с отсчета k
COLS = 5 # созвездий в одной строке (10 - все в один ряд)
rows = -(-SPS // COLS)
fig2, axs = plt.subplots(rows, COLS, figsize=(3.2 * COLS, 3.4 * rows), layout="constrained", squeeze=False)
for k, ax in enumerate(axs.ravel()):
    if k >= SPS:
        ax.axis("off")
        continue
    ax.scatter(i_f[a:b][k::SPS], q_f[a:b][k::SPS], s=1, alpha=0.1, color="green", rasterized=True)
    setup_iq(ax, f"с отсчета {k}" + (" (макс. модуль)" if k == off else ""))
    ax.title.set_fontsize(10)
fig2.suptitle(f"Буферы {a // CHUNK}..{b // CHUNK} (отсчеты {a}..{b})")

# ошибка схемы Гарднера от фазы стробирования: e = Re{(y[k] - y[k-1]) * conj(y[k-1/2])}, усредненная по участку
z = i_f + 1j * q_f
def interp(t): # линейная интерполяция между соседними отсчетами
    n = np.floor(t).astype(int)
    return z[n] + (t - n) * (z[n + 1] - z[n])

taus = np.arange(0, SPS + 0.01, 0.1) # фаза стробирования в отсчетах
k = np.arange(1, (b - a) // SPS - 1)
g_err = []
for tau in taus:
    t = a + tau + k * SPS
    y, y_prev, y_mid = interp(t), interp(t - SPS), interp(t - SPS / 2)
    g_err.append(np.mean(np.real((y - y_prev) * np.conj(y_mid))) / np.mean(np.abs(y) ** 2))

# отдельное окно: ошибка Гарднера от фазы стробирования
fig3, axg = plt.subplots(figsize=(7, 5), layout="constrained")
axg.plot(taus, g_err, color="purple")
axg.axhline(0, color="black", lw=0.8)
axg.axvline(off, color="gray", lw=0.8, ls="--", label=f"найденное смещение {off}")
axg.set_title(f"Ошибка Гарднера от фазы стробирования, буферы {a // CHUNK}..{b // CHUNK}")
axg.set_xlabel("фаза стробирования, отсчетов")
axg.set_ylabel("ошибка (норм.)")
axg.set_xlim(0, SPS)
axg.grid(True, alpha=0.3)
axg.legend(loc="upper right")

# символьная синхронизация: интерполятор -> детектор Гарднера -> ПИ-фильтр -> контроллер интерполяции
theta = BLOOP / (SPS * (ZETA + 0.25 / ZETA))
delta = 1 + 2 * ZETA * theta + theta ** 2
ProportionalGain = -4 * ZETA * theta / (delta * GD * SPS) # G1
IntegratorGain = -4 * theta ** 2 / (delta * GD * SPS) # G2

alpha = 0.5
InterpFilterCoeff = np.array([[0, 0, 1, 0], # квадратичный интерполятор
                              [-alpha, 1 + alpha, -(1 - alpha), -alpha],
                              [alpha, -alpha, -alpha, alpha]])
InterpFilterState = np.zeros(3, dtype=complex)
TEDBuffer = np.zeros(SPS, dtype=complex)
TriggerHistory = np.zeros(SPS, dtype=bool)
Trigger = False
mu, Counter = 0.0, 0.0
LoopFilterState, LoopPreviousInput = 0.0, 0.0

zs = z[a:b]
zs = zs / np.sqrt(np.mean(np.abs(zs) ** 2)) # символ единичной амплитуды, как в примерах книги
sync_sym, sync_tau = [], []
for n in range(len(zs)):
    # интерполятор
    ySeq = np.concatenate(([zs[n]], InterpFilterState))
    filtOut = np.sum((InterpFilterCoeff @ ySeq) * np.array([1, mu, mu ** 2]))
    InterpFilterState = ySeq[:3]
    mu_used = mu
    # детектор ошибки Гарднера
    if Trigger:
        sync_sym.append(filtOut)
        sync_tau.append(n - 2 + mu_used) # mu = 0 соответствует отсчету n-2
    if Trigger and not TriggerHistory[1:].any():
        mid = (TEDBuffer[SPS // 2 - SPS % 2] + TEDBuffer[SPS // 2]) / 2
        e = np.real(mid) * (np.real(TEDBuffer[0]) - np.real(filtOut)) + np.imag(mid) * (np.imag(TEDBuffer[0]) - np.imag(filtOut))
    else:
        e = 0.0
    nTrig = TriggerHistory[1:].sum() + Trigger
    if nTrig == 1:
        TEDBuffer = np.concatenate((TEDBuffer[1:], [filtOut]))
    elif nTrig > 1:
        TEDBuffer = np.concatenate((TEDBuffer[2:], [0, filtOut]))
    # ПИ-фильтр петли
    loopFiltOut = LoopPreviousInput + LoopFilterState
    g = e * ProportionalGain + loopFiltOut
    LoopFilterState = loopFiltOut
    LoopPreviousInput = e * IntegratorGain
    # контроллер интерполяции
    d = g + 1 / SPS
    TriggerHistory = np.append(TriggerHistory[1:], Trigger)
    Trigger = Counter < d
    if Trigger:
        mu = Counter / d
    Counter = (Counter - d) % 1
sync_sym = np.array(sync_sym) * np.sqrt(np.mean(np.abs(z[a:b]) ** 2))
sync_tau = np.array(sync_tau)
print(f"Синхронизация: символов {len(sync_sym)}, шаг в среднем {np.diff(sync_tau).mean():.4f} отсчета на символ, положение в конце {np.median(sync_tau[-500:] % SPS):.2f}")

# отдельное окно: созвездие после синхронизации и положение отсчета в символе (tau = mu * Ts)
fig4, (axs1, axs2) = plt.subplots(1, 2, figsize=(11, 5), layout="constrained")
axs1.scatter(sync_sym.real, sync_sym.imag, s=2, alpha=0.1, color="green", rasterized=True)
setup_iq(axs1, f"Созвездие после синхронизации ({len(sync_sym)} символов)")
axs2.plot(sync_tau % SPS, ".", ms=2, color="purple")
axs2.axhline(off, color="gray", lw=0.8, ls="--", label=f"фикс. смещение {off}")
axs2.set_ylim(0, SPS)
axs2.set_title("Положение отсчета внутри символа")
axs2.set_xlabel("номер символа")
axs2.set_ylabel("отсчет внутри символа")
axs2.grid(True, alpha=0.3)
axs2.legend(loc="upper right")
fig4.suptitle(f"Буферы {a // CHUNK}..{b // CHUNK}, BLOOP={BLOOP}, ZETA={ZETA}, GD={GD}")

plt.show()