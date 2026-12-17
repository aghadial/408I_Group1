#!/usr/bin/env python3

import rospy, rospkg, os
import numpy as np
from scipy.signal import resample
from scipy.io.wavfile import read as wav_read
from scipy.fftpack import dct
from scipy.spatial.distance import cdist
from audio_common_msgs.msg import AudioData
from std_msgs.msg import String, Float32

SR = 48000
FRAME = 1200      # 25 ms
HOP = 480        # 10 ms
NFFT = 2048
N_MELS = 26
N_MFCC = 13


def mel_filterbank(n_mels=N_MELS, n_fft=NFFT, sr=SR, fmin=100.0, fmax=7000.0):
    hz2mel = lambda f: 2595.0 * np.log10(1.0 + f / 700.0)
    mel2hz = lambda m: 700.0 * (10 ** (m / 2595.0) - 1.0)
    mels = np.linspace(hz2mel(fmin), hz2mel(fmax), n_mels + 2)
    bins = np.floor((n_fft + 1) * mel2hz(mels) / sr).astype(int)
    fb = np.zeros((n_mels, n_fft // 2 + 1))
    for m in range(1, n_mels + 1):
        l, c, r = bins[m - 1], bins[m], bins[m + 1]
        for k in range(l, c):
            fb[m - 1, k] = (k - l) / max(c - l, 1)
        for k in range(c, r):
            fb[m - 1, k] = (r - k) / max(r - c, 1)
    return fb

MEL_FB = mel_filterbank()
WINDOW = np.hamming(FRAME)

def mfcc(signal):
    """Return (frames, N_MFCC-1) MFCCs, mean/variance normalized per clip."""
    signal = np.asarray(signal, dtype=np.float64)
    signal = np.append(signal[0], signal[1:] - 0.97 * signal[:-1])  # pre-emphasis
    if len(signal) < FRAME:
        signal = np.pad(signal, (0, FRAME - len(signal)))
    n_frames = 1 + (len(signal) - FRAME) // HOP
    idx = np.arange(FRAME)[None, :] + HOP * np.arange(n_frames)[:, None]
    frames = signal[idx] * WINDOW
    power = np.abs(np.fft.rfft(frames, n=NFFT)) ** 2 / NFFT
    mel = np.log(power @ MEL_FB.T + 1e-10)
    feats = dct(mel, type=2, axis=1, norm='ortho')[:, 1:N_MFCC]  # drop c0 (energy)
    feats = (feats - feats.mean(axis=0)) / (feats.std(axis=0) + 1e-8)
    return feats


def dtw_distance(a, b):
    """Length-normalized DTW distance between two feature sequences."""
    cost = cdist(a, b, metric='euclidean')
    n, m = cost.shape
    acc = np.full((n + 1, m + 1), np.inf)
    acc[0, 0] = 0.0
    for i in range(1, n + 1):
        for j in range(1, m + 1):
            acc[i, j] = cost[i - 1, j - 1] + min(acc[i - 1, j],
                                                 acc[i, j - 1],
                                                 acc[i - 1, j - 1])
    return acc[n, m] / (n + m)


def trim(signal, frac):
    peak = np.max(np.abs(signal))
    if peak == 0:
        return signal
    active = np.where(np.abs(signal) > frac * peak)[0]
    return signal[active[0]:active[-1] + 1] if len(active) else signal


class CommandRecognizer:
    def __init__(self):
        rospy.init_node('command_node')

        pkg_path = rospkg.RosPack().get_path('marco_polo')
        data_path = os.path.join(pkg_path, 'data')

        self.channels = rospy.get_param('~channels', 1)
        self.amp_threshold = rospy.get_param('~amp_threshold', 1200)    # int16 peak to start listening
        self.trim_frac = rospy.get_param('~trim_frac', 0.05)           # silence trim, fraction of peak
        self.end_silence = rospy.get_param('~end_silence', 0.25)       # s of quiet = word finished
        self.max_dist = rospy.get_param('~max_dist', 4.0)              # reject if best distance above this
        self.min_margin = rospy.get_param('~min_margin', 0.1)         # best must beat 2nd by this fraction

        self.command_names = ["Begin", "Stop", "Polo", "Marco"]
        files = ['begin.wav', 'stop.wav', 'polo.wav', 'marco.wav']
        self.refs = [mfcc(self.load_reference(os.path.join(data_path, f))) for f in files]

        longest = max(int(len(r) * HOP) for r in self.refs) + FRAME
        buffer_len = int(longest * 1.5) + int(0.5 * SR)
        self.audio_buffer = np.zeros(buffer_len, dtype=np.float32)

        self.last_command = "No command"
        self.last_trigger = rospy.Time(0)

        self.audio_sub = rospy.Subscriber('/audio', AudioData, self.audio_callback, queue_size=10)
        self.command_pub = rospy.Publisher('/audio/command', String, queue_size=10)
        self.level_pub = rospy.Publisher('/audio/level', Float32, queue_size=10)

    def load_reference(self, filepath):
        sr, data = wav_read(filepath)
        if data.ndim > 1:
            data = data[:, 0]
        data = data.astype(np.float64)
        if sr != SR:
            data = resample(data, int(len(data) * SR / sr))
        return trim(data, self.trim_frac)

    def publish_last(self):
        self.command_pub.publish(self.last_command)

    def audio_callback(self, msg):
        chunk = np.frombuffer(msg.data, dtype=np.int16).astype(np.float32)
        if len(chunk) == 0:
            return
        mic = chunk[0::self.channels] if self.channels > 1 else chunk

        n = min(len(mic), len(self.audio_buffer))
        self.audio_buffer = np.roll(self.audio_buffer, -n)
        self.audio_buffer[-n:] = mic[-n:]

        # Cooldown after a detection
        if (rospy.Time.now() - self.last_trigger).to_sec() < 1.0:
            self.publish_last()
            return

        peak = np.max(np.abs(self.audio_buffer))
        if peak < self.amp_threshold:
            self.publish_last()
            return

        # Only classify once the word has ended (quiet tail), so we never
        # score a half-finished word.
        tail_len = int(self.end_silence * SR)
        tail_peak = np.max(np.abs(self.audio_buffer[-tail_len:]))
        if tail_peak > 0.15 * peak:
            self.publish_last()
            return

        word = trim(self.audio_buffer, self.trim_frac).copy()

        if len(word) < 7200:  # shorter than 0.15 s: click/noise
            self.audio_buffer.fill(0)
            self.publish_last()
            return

        feats = mfcc(word)
        dists = [dtw_distance(feats, ref) for ref in self.refs]
        rospy.loginfo(f"Distances (lower = better): {[round(d, 3) for d in dists]}")

        order = np.argsort(dists)
        best, second = dists[order[0]], dists[order[1]]
        self.audio_buffer.fill(0)

        if best > self.max_dist or (second - best) / second < self.min_margin:
            self.publish_last()
            return

        self.last_command = self.command_names[order[0]]
        self.last_trigger = rospy.Time.now()

        if self.last_command == "Polo":
            level = float(np.sqrt(np.mean(np.square(word.astype(np.float64)))))
            self.level_pub.publish(Float32(level))

        rospy.loginfo(f"Heard: {self.last_command}")  
        self.publish_last()


if __name__ == '__main__':
    try:
        CommandRecognizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass