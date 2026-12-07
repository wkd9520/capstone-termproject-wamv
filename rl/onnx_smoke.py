#!/usr/bin/env python3
"""P0 smoke test: load the robot-deployed ML-Agents ONNX policies with onnxruntime,
run a few steps with dummy observations, feed the LSTM state back, report shapes/timing.

Usage: python3 onnx_smoke.py MODEL.onnx [MODEL2.onnx ...]
"""
import sys
import time

import numpy as np
import onnxruntime as ort


def dummy_feeds(sess, rng, mem):
    feeds = {}
    for i in sess.get_inputs():
        shape = [1 if not isinstance(d, int) else d for d in i.shape]
        if i.name == 'recurrent_in':
            feeds[i.name] = mem
        elif i.name == 'action_masks':
            feeds[i.name] = np.ones(shape, dtype=np.float32)
        elif i.name == 'obs_0':
            # ray sensor pairs (hit flag, normalised distance): "nothing hit, max range"
            x = np.zeros(shape, dtype=np.float32)
            x[:, 1::2] = 1.0
            feeds[i.name] = x
        else:
            feeds[i.name] = rng.uniform(-0.1, 0.1, size=shape).astype(np.float32)
    return feeds


def main(paths):
    rng = np.random.default_rng(0)
    so = ort.SessionOptions()
    so.log_severity_level = 3
    for p in paths:
        sess = ort.InferenceSession(p, sess_options=so, providers=['CPUExecutionProvider'])
        print(f'== {p}')
        for i in sess.get_inputs():
            print(f'   in  {i.name:28s} {i.shape} {i.type}')
        outs = [o.name for o in sess.get_outputs()]
        for o in sess.get_outputs():
            print(f'   out {o.name:28s} {o.shape}')
        mem_shape = [1, 1, 128]
        for i in sess.get_inputs():
            if i.name == 'recurrent_in':
                mem_shape = [1 if not isinstance(d, int) else d for d in i.shape]
        mem = np.zeros(mem_shape, dtype=np.float32)
        t0 = time.perf_counter()
        n = 20
        for k in range(n):
            res = dict(zip(outs, sess.run(outs, dummy_feeds(sess, rng, mem))))
            if 'recurrent_out' in res:
                mem = res['recurrent_out'].reshape(mem_shape).astype(np.float32)
            if k < 3 or k == n - 1:
                act = res.get('deterministic_continuous_actions')
                print(f'   step {k:2d}  det_action (throttle, steer) = {np.round(act.ravel(), 4)}'
                      f'  |mem| = {np.linalg.norm(mem):.3f}')
        dt = (time.perf_counter() - t0) / n * 1000
        meta = {k: res[k].ravel().tolist() for k in ('version_number', 'memory_size',
                                                      'continuous_action_output_shape') if k in res}
        print(f'   meta {meta}')
        print(f'   mean inference {dt:.2f} ms/step  (budget at 10 Hz: 100 ms)')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
