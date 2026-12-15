"""TFLite object-detector worker for perception.py.

Runs under the system Python 3.5 (DexterOS's Python 3.6 cannot load a TFLite
runtime built for this Raspbian).  Protocol on stdin/stdout:
  start: writes {"ready": true, "input": [h, w]}
  in   : 4-byte big-endian length + raw RGB uint8 frame of the model input size
  out  : {"ms": inference_ms, "dets": [[class_id, score, ymin, xmin, ymax, xmax], ...]}
"""
import json
import struct
import sys
import time

import numpy as np
from tflite_runtime.interpreter import Interpreter


def main():
    model = sys.argv[1]
    threads = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    it = Interpreter(model, num_threads=threads)
    it.allocate_tensors()
    inp = it.get_input_details()[0]
    outs = it.get_output_details()
    h, w = int(inp["shape"][1]), int(inp["shape"][2])
    out, rd = sys.stdout, sys.stdin.buffer
    out.write(json.dumps({"ready": True, "input": [h, w]}) + "\n")
    out.flush()
    while True:
        hdr = rd.read(4)
        if len(hdr) < 4:
            return
        n = struct.unpack(">I", hdr)[0]
        data = rd.read(n)
        if len(data) < n:
            return
        x = np.frombuffer(data, np.uint8).reshape(1, h, w, 3)
        t = time.time()
        it.set_tensor(inp["index"], x)
        it.invoke()
        ms = (time.time() - t) * 1000.0
        boxes, classes, scores = (it.get_tensor(outs[i]["index"])[0] for i in range(3))
        dets = [[int(c), round(float(s), 3)] + [round(float(v), 4) for v in b]
                for b, c, s in zip(boxes, classes, scores) if s >= 0.3]
        out.write(json.dumps({"ms": round(ms, 1), "dets": dets}) + "\n")
        out.flush()


if __name__ == "__main__":
    main()
