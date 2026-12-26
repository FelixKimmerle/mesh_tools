"""Builds face_models.bin, the networks of the viewer's face tracking, from the published models.

Only needed to change the models; face_models.bin is part of the repository.

    python convert_face_models.py yunet.onnx face_landmark.tflite canonical_face_model.obj face_models.bin

(needs numpy, onnx and tflite). The inputs, unchanged from their projects:

* YuNet face detector, MIT, (c) 2020 Shiqi Yu:
  https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet
  face_detection_yunet_2023mar.onnx
* MediaPipe Face Mesh and its canonical face model, Apache-2.0, (c) The MediaPipe Authors:
  https://github.com/google-ai-edge/mediapipe
  modules/face_landmark/face_landmark.tflite, modules/face_geometry/data/canonical_face_model.obj

Both networks become lists of the few operations tracking/nn.cpp knows. The file is little endian:

    "MTFACE01"
    int32 n_models, then for each model:
        int32 input_channels, n_slots, n_ops, n_outputs, output slots [n_outputs]
        int32 ops [n_ops][11]: kind, in0, in1, out, kernel, stride, pad_begin, pad_end,
                               channels_in, channels_out, offset of the weights
    int32 n_weights, float16 weights [n_weights], padded to 4 bytes
    int32 n_points, float32 points [n_points][3]   canonical face: mm, x right, y down, z away from
                                                   the camera, for a face looking at the camera

Weights of an operation: conv [out][k][k][in] then bias [out]; depthwise [k][k][c] then bias [c];
prelu [c]. Tensors are height x width x channels; a slot is reused once its tensor is not needed
(not slot 0, the input).
"""

import struct
import sys

import numpy as np

CONV, DEPTHWISE, PRELU, RELU, ADD, MAXPOOL, UPSAMPLE, PAD = range(8)


class Model:
    def __init__(self, name):
        self.name = name
        self.ops = []  # [kind, inputs, output, kernel, stride, pad0, pad1, cin, cout, weights]
        self.outputs = []

    def add(self, kind, inputs, output, cin, cout, weights=(), kernel=1, stride=1, pads=(0, 0)):
        flat = np.concatenate([np.asarray(w, np.float64).ravel() for w in weights]) if len(weights) else np.zeros(0)
        self.ops.append([kind, list(inputs), output, kernel, stride, *pads, cin, cout, flat])

    def write(self, blob, input_name, input_channels):
        """The model's records, tensors assigned to slots (slot 0: the input)."""
        last_use = {n: len(self.ops) for n in self.outputs}
        for i, op in enumerate(self.ops):
            for n in op[1]:
                last_use[n] = max(last_use.get(n, 0), i)
        slots, free, count = {input_name: 0}, [], 1
        records = []
        for i, (kind, inputs, output, kernel, stride, p0, p1, cin, cout, weights) in enumerate(self.ops):
            ins = [slots[n] for n in inputs]
            done = [slots[n] for n in dict.fromkeys(inputs) if last_use[n] == i]
            if kind in (PRELU, RELU, ADD) and ins[0] in done and ins[0] != 0:  # in place
                out = ins[0]
                done.remove(out)
            elif free:
                out = free.pop()
            else:
                out, count = count, count + 1
            free += [slot for slot in done if slot != 0]  # the input stays: it can be run again
            slots[output] = out
            offset = sum(len(b) for b in blob)
            blob.append(weights)
            records.append([kind, ins[0], ins[1] if len(ins) > 1 else -1, out, kernel, stride, p0, p1, cin, cout, offset])
        data = struct.pack("<4i", input_channels, count, len(records), len(self.outputs))
        data += np.array([slots[n] for n in self.outputs], "<i4").tobytes() + np.array(records, "<i4").tobytes()
        print(f"{self.name}: {len(records)} operations, {count} slots, {sum(len(o[9]) for o in self.ops)} weights")
        return data


def yunet(path):
    import onnx
    from onnx import numpy_helper

    graph = onnx.load(path).graph
    const = {i.name: numpy_helper.to_array(i) for i in graph.initializer}
    m = Model("yunet")
    channels = {"input": 3}
    head = {}  # the reshaped / transposed / sigmoid outputs -> the convolution they come from
    for n in graph.node:
        attr = {a.name: onnx.helper.get_attribute_value(a) for a in n.attribute}
        x, y = n.input[0], n.output[0]
        if n.op_type == "Conv":
            w, b = const[n.input[1]], const[n.input[2]]
            cout, k, cin = w.shape[0], w.shape[2], channels[x]
            pads = (attr["pads"][0], attr["pads"][2])
            if attr["group"] == cin and cin == cout:
                m.add(DEPTHWISE, [x], y, cin, cout, [w[:, 0].transpose(1, 2, 0), b], k, attr["strides"][0], pads)
            else:
                assert attr["group"] == 1
                m.add(CONV, [x], y, cin, cout, [w.transpose(0, 2, 3, 1), b], k, attr["strides"][0], pads)
            channels[y] = cout
        elif n.op_type == "Relu":
            m.add(RELU, [x], y, channels[x], channels[x])
            channels[y] = channels[x]
        elif n.op_type == "MaxPool":
            assert attr["kernel_shape"] == [2, 2] and attr["strides"] == [2, 2]
            m.add(MAXPOOL, [x], y, channels[x], channels[x], kernel=2, stride=2)
            channels[y] = channels[x]
        elif n.op_type == "Resize":
            assert attr["mode"] == b"nearest"
            m.add(UPSAMPLE, [x], y, channels[x], channels[x])
            channels[y] = channels[x]
        elif n.op_type == "Add":
            m.add(ADD, n.input, y, channels[x], channels[x])
            channels[y] = channels[x]
        else:
            assert n.op_type in ("Transpose", "Reshape", "Sigmoid"), n.op_type
            head[y] = head.get(x, x)
    m.outputs = [head[o.name] for o in graph.output]
    assert [o.name for o in graph.output] == [f"{h}_{s}" for h in ("cls", "obj", "bbox", "kps") for s in (8, 16, 32)]
    return m


def face_mesh(path):
    import tflite

    model = tflite.Model.GetRootAsModel(open(path, "rb").read(), 0)
    graph = model.Subgraphs(0)
    names = {v: k for k, v in vars(tflite.BuiltinOperator).items() if isinstance(v, int)}
    shape = lambda t: [int(v) for v in graph.Tensors(t).ShapeAsNumpy()]
    const = {}

    def load(t):
        tensor = graph.Tensors(t)
        data = model.Buffers(tensor.Buffer()).DataAsNumpy()
        if isinstance(data, np.ndarray) and len(data):
            dtype = {tflite.TensorType.FLOAT16: "<f2", tflite.TensorType.FLOAT32: "<f4", tflite.TensorType.INT32: "<i4"}
            const[t] = np.frombuffer(data.tobytes(), dtype[tensor.Type()]).reshape(shape(t))

    for t in range(graph.TensorsLength()):
        load(t)
    m = Model("face_mesh")
    for i in range(graph.OperatorsLength()):
        op = graph.Operators(i)
        code = model.OperatorCodes(op.OpcodeIndex())
        kind = names[max(code.BuiltinCode(), code.DeprecatedBuiltinCode())]
        ins, out = [int(v) for v in op.InputsAsNumpy()], int(op.OutputsAsNumpy()[0])
        if kind == "DEQUANTIZE":
            const[out] = const[ins[0]]
            continue
        x, cin, cout = ins[0], shape(ins[0])[3], shape(out)[3]
        if kind in ("CONV_2D", "DEPTHWISE_CONV_2D"):
            o = tflite.Conv2DOptions() if kind == "CONV_2D" else tflite.DepthwiseConv2DOptions()
            o.Init(op.BuiltinOptions().Bytes, op.BuiltinOptions().Pos)
            assert o.FusedActivationFunction() == 0 and o.StrideW() == o.StrideH()
            w, k, s = const[ins[1]], const[ins[1]].shape[1], o.StrideW()
            total = max((shape(out)[1] - 1) * s + k - shape(x)[1], 0) if o.Padding() == tflite.Padding.SAME else 0
            pads = (total // 2, total - total // 2)  # TensorFlow's SAME: the odd one at the end
            if kind == "CONV_2D":
                m.add(CONV, [x], out, cin, cout, [w, const[ins[2]]], k, s, pads)
            else:
                assert o.DepthMultiplier() == 1
                m.add(DEPTHWISE, [x], out, cin, cout, [w[0], const[ins[2]]], k, s, pads)
        elif kind == "PRELU":
            m.add(PRELU, [x], out, cin, cin, [const[ins[1]]])
        elif kind == "ADD":
            m.add(ADD, ins, out, cin, cin)
        elif kind == "MAX_POOL_2D":
            m.add(MAXPOOL, [x], out, cin, cin, kernel=2, stride=2)
        else:
            assert kind == "PAD" and const[ins[1]][:3].sum() == 0 and const[ins[1]][3, 0] == 0, kind
            m.add(PAD, [x], out, cin, cout)
    m.outputs = [int(v) for v in graph.OutputsAsNumpy()]
    return m, int(graph.InputsAsNumpy()[0])


def main(yunet_path, mesh_path, canonical_path, out_path):
    blob = []
    detector = yunet(yunet_path)
    landmarks, mesh_input = face_mesh(mesh_path)
    data = b"MTFACE01" + struct.pack("<i", 2)
    data += detector.write(blob, "input", 3) + landmarks.write(blob, mesh_input, 3)
    weights = np.concatenate(blob).astype("<f2")
    assert np.isfinite(weights).all()
    data += struct.pack("<i", len(weights)) + weights.tobytes()
    data += b"\0" * (-len(data) % 4)
    points = np.array([l.split()[1:4] for l in open(canonical_path) if l.startswith("v ")], np.float64)
    points *= [10, -10, -10]  # cm, y up, z to the camera -> mm, y down, z away
    assert points.shape == (468, 3)
    data += struct.pack("<i", len(points)) + points.astype("<f4").tobytes()
    open(out_path, "wb").write(data)
    print(f"{out_path}: {len(data)} bytes")


if __name__ == "__main__":
    main(*sys.argv[1:5])
