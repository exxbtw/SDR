import numpy as np
import matplotlib.pyplot as plt

NAME = "/Users/user/VSCODE/SDR/dev/build/rxdata.pcm" 
SPS = 10 # отсчетов на символ
MTU = 1920 # размер буфера

CHUNK = MTU # комплексных отсчетов одного буфера в файле (без заголовка)

START_BUF = 5500 # с какого буфера брать участок для scatter и созвездий
NUM_BUF = 20 # сколько буферов брать (по всему файлу созвездия сливаются из-за дрейфа тактов)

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

# символьная синхронизация (по участку)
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

# ошибка схемы Гарднера от фазы стробирования, усредненная по участку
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

#ошибка Гарднера от фазы стробирования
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

plt.show()