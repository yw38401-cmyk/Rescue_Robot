"""SEARCH numerical fast paths; original score/NMS decisions are retained."""

import numpy as np

NUM_CLASSES = 4
HEAD_CHANNELS = 27
ANCHORS = np.asarray(
    [
        [[10.0, 13.0], [16.0, 30.0], [33.0, 23.0]],
        [[30.0, 61.0], [62.0, 45.0], [59.0, 119.0]],
        [[116.0, 90.0], [156.0, 198.0], [373.0, 326.0]],
    ],
    dtype=np.float32,
)

def sigmoid(values):
    values = np.clip(values, -50.0, 50.0)
    return 1.0 / (1.0 + np.exp(-values))

def output_array(output):
    shape = tuple(int(value) for value in output.properties.shape)
    array = np.asarray(output.buffer)
    if array.dtype != np.float32:
        array = array.astype(np.float32, copy=False)
    expected = int(np.prod(shape))
    if array.size < expected:
        raise ValueError(
            f"output buffer has {array.size} elements, expected {expected}"
        )
    return np.ascontiguousarray(array.reshape(-1)[:expected].reshape(shape))

def decode_yolov5(outputs, input_width, input_height, score_threshold):
    """Decode raw two-class YOLOv5 [1,H,W,21] logits."""
    heads = []
    for output in outputs:
        array = output_array(output)
        if (
            array.ndim != 4
            or array.shape[0] != 1
            or array.shape[-1] != HEAD_CHANNELS
        ):
            raise ValueError(f"unexpected YOLO output shape {array.shape}")
        heads.append(array[0])

    # Associate 80/40/20 grids with small/medium/large anchors even if the
    # runtime changes the returned output order.
    heads.sort(key=lambda item: item.shape[0] * item.shape[1], reverse=True)
    all_boxes = []
    all_scores = []
    all_class_ids = []

    for level, prediction in enumerate(heads):
        grid_height, grid_width, channels = prediction.shape
        if channels != HEAD_CHANNELS:
            raise ValueError(f"unexpected channel count {channels}")
        prediction = prediction.reshape(
            grid_height,
            grid_width,
            3,
            5 + NUM_CLASSES,
        )
        # A final score cannot exceed objectness. Filter on objectness first so
        # sparse SEARCH frames do not evaluate sigmoid/argmax over every class
        # of all 25,200 anchor positions on the ARM CPU.
        # Conservative logit prefilter. Final confidence uses the original
        # clipped sigmoid and threshold, preserving decisions near boundaries.
        if 0.001 < score_threshold < 0.999:
            cutoff = np.log(score_threshold / (1.0 - score_threshold)) - 0.01
            ys, xs, anchor_ids = np.nonzero(prediction[..., 4] >= cutoff)
        else:
            objectness = sigmoid(prediction[..., 4])
            ys, xs, anchor_ids = np.nonzero(objectness >= score_threshold)
        if xs.size == 0:
            continue

        selected = sigmoid(prediction[ys, xs, anchor_ids])
        selected_class_probabilities = selected[:, 5:]
        selected_class_ids = np.argmax(selected_class_probabilities, axis=1)
        selected_class_probability = np.max(
            selected_class_probabilities, axis=1
        )
        selected_confidence = (
            selected[:, 4] * selected_class_probability
        )
        accepted = selected_confidence >= score_threshold
        if not np.any(accepted):
            continue
        ys = ys[accepted]
        xs = xs[accepted]
        anchor_ids = anchor_ids[accepted]
        selected = selected[accepted]
        selected_class_ids = selected_class_ids[accepted]
        selected_confidence = selected_confidence[accepted]
        stride_x = input_width / float(grid_width)
        stride_y = input_height / float(grid_height)
        centers_x = (selected[:, 0] * 2.0 - 0.5 + xs) * stride_x
        centers_y = (selected[:, 1] * 2.0 - 0.5 + ys) * stride_y
        widths = (selected[:, 2] * 2.0) ** 2 * ANCHORS[level, anchor_ids, 0]
        heights = (selected[:, 3] * 2.0) ** 2 * ANCHORS[level, anchor_ids, 1]
        boxes = np.column_stack(
            (
                centers_x - widths / 2.0,
                centers_y - heights / 2.0,
                centers_x + widths / 2.0,
                centers_y + heights / 2.0,
            )
        ).astype(np.float32, copy=False)
        all_boxes.append(boxes)
        all_scores.append(selected_confidence.astype(np.float32, copy=False))
        all_class_ids.append(selected_class_ids.astype(np.int64, copy=False))

    if not all_boxes:
        return (
            np.empty((0, 4), dtype=np.float32),
            np.empty(0, dtype=np.float32),
            np.empty(0, dtype=np.int64),
        )
    return (
        np.concatenate(all_boxes),
        np.concatenate(all_scores),
        np.concatenate(all_class_ids),
    )

def nms(boxes, scores, threshold, max_detections):
    """Run ordinary NMS over one class of boxes."""
    if boxes.size == 0:
        return np.empty(0, dtype=np.int64)
    areas = np.maximum(0.0, (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1]))
    order = np.argsort(scores)[::-1]
    keep = []
    while order.size and len(keep) < max_detections:
        current = int(order[0])
        keep.append(current)
        if order.size == 1:
            break
        remaining = order[1:]
        xx1 = np.maximum(boxes[current, 0], boxes[remaining, 0])
        yy1 = np.maximum(boxes[current, 1], boxes[remaining, 1])
        xx2 = np.minimum(boxes[current, 2], boxes[remaining, 2])
        yy2 = np.minimum(boxes[current, 3], boxes[remaining, 3])
        inter_w = np.maximum(0.0, xx2 - xx1)
        inter_h = np.maximum(0.0, yy2 - yy1)
        intersection = inter_w * inter_h
        current_area = areas[current]
        remaining_area = areas[remaining]
        union = current_area + remaining_area - intersection
        iou = intersection / np.maximum(union, 1e-7)
        order = remaining[iou <= threshold]
    return np.asarray(keep, dtype=np.int64)
