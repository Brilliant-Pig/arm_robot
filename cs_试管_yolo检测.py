# -*- coding: utf-8 -*-
"""YOLO 试管检测：基于腐蚀算法经验规划的新方案。

== 设计思路（对应 cs_腐蚀_3_最终版.py 的传统流水线） ==

传统腐蚀算法流水线：
  灰度化 -> 中央 ROI -> CLAHE 增强 -> Otsu/自适应阈值掩膜
  -> 形态学开闭 + 腐蚀去噪 -> 距离变换生成圆心候选
  -> Hough 圆补足 -> 局部环形对比度/中心亮度/饱和度过滤
  -> 圆心 NMS -> 按 y 再 x 排序输出像素坐标

痛点：
  1. 阈值（对比度>=7、中心亮度 40~210、饱和度<190）全部手工标定，
     换托盘颜色、光照或液体颜色就要重调；
  2. 白/蓝/黄托盘各写了一条专用分支，逻辑分散难维护；
  3. 半径范围 (14~48 px) 与拍摄距离强耦合，换分辨率需重新标定。

YOLO 方案如何取代各阶段：
  | 传统阶段                    | YOLO 替代                              |
  |-----------------------------|----------------------------------------|
  | 阈值掩膜 + 腐蚀             | Backbone 自动学习边缘/纹理特征         |
  | 距离变换候选圆心            | Detection Head 直接回归边界框          |
  | 环形对比度区分试管/空孔     | 分类分支学习"试管 vs 空孔"差异         |
  | 多托盘颜色分支              | 多样化训练数据统一学习                 |
  | 手写圆心 NMS                | YOLO 内置 NMS（IoU 阈值可调）          |

保持不变的部分：
  1. 输出格式与旧算法兼容：原图像素坐标 (x, y) + 半径估计 r，
     按 y 再 x 排序，方便机械臂按格抓取；
  2. 推理时可选 ROI 裁剪 (--use-roi)，与旧算法的中央 90%x86% 一致，
     减少画面边缘误检；默认全图检测，兼容网络下载的多样测试图。

数据集准备（从网络下载图片并标注后，放入 tube_dataset）：
  tube_dataset/
    data.yaml              # validate 模式自动生成
    images/train/*.jpg     # 约 80% 训练图
    images/val/*.jpg       # 约 20% 验证图
    labels/train/*.txt     # YOLO 格式: class_id cx cy w h（归一化 0~1）
    labels/val/*.txt

标注建议（补充空孔数据后）：
  1. class 0=glass_tube，class 1=capped_tube，class 2=empty_well；
  2. glass_tube / capped_tube 标注插了试管的孔位，empty_well 标注空孔；
  3. 加强筋、盒边和背景不标；框紧贴试管或孔的外轮廓，不要留大边距；
  4. 遮挡超过一半的试管也标出可见部分；
  5. 建议 >=200 张，覆盖不同光照/角度/托盘颜色，网络图与固定机位实拍图混合。

使用流程（Roboflow Universe 下载后）：
  1. 在 Roboflow Universe 找到目标数据集，选择 "YOLOv8/YOLOv11" 格式下载 zip
  2. python cs_试管_yolo检测.py --mode import-roboflow --roboflow 下载的.zip --dataset tube_dataset
     （或直接传解压后的文件夹；也可用 --dataset tube_roboflow 放独立目录，避免和现有数据混）
  3. python cs_试管_yolo检测.py --mode validate --dataset tube_dataset
  4. python cs_试管_yolo检测.py --mode train --dataset tube_dataset
  5. python cs_试管_yolo检测.py --mode predict --input 某张图片.jpg \
         --weights tube_dataset/runs/train/weights/best.pt
     （--input 也可以是整个文件夹；加 --use-roi 裁剪中央区域，--compare 叠加旧算法对比）
  6. python cs_试管_yolo检测.py --mode export --weights tube_dataset/runs/train/weights/best.pt

进程内接口（其他模块 import 使用，为后续改写 ROS 预留）：
  from cs_试管_yolo检测 import detect_centers
  points = detect_centers("某张图.jpg", "runs/train/weights/best.pt")
  # -> [{"id": 1, "cx": 312.5, "cy": 145.2}, ...]
  # 有几个框返回几个点；id 按 y 再 x 连续编号（机械臂按格抓取契约）；
  # 坐标为原图像素坐标；改写 ROS 时返回值可直接作为消息数据源。

机械臂新流程请优先使用 detect_grid：
  from cs_试管_yolo检测 import detect_grid
  result = detect_grid("某张图.jpg", "runs/grid_v1/weights/best.pt")
  # result["grid_wells"] -> [{"slot_id": "r03c07", "state": "empty", ...}, ...]
  # result["tubes"] -> state == occupied 的槽位
  # result["empty_wells"] -> state == empty 的槽位
  # result["unassigned_tubes"] -> 检测到但无法归入孔阵的试管
"""

import argparse
import csv
import math
import json
import shutil
import tempfile
import sys
from pathlib import Path

import cv2
import numpy as np

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
DEFAULT_DATASET = "tube_dataset"
DEFAULT_INPUT = r"C:\Users\BlueLR\Pictures\OrangePi"
LEGACY_SCRIPT = "cs_腐蚀_3_最终版.py"
DEFAULT_KIT_JSON = str(Path(__file__).resolve().parent / "kit_models.json")
DEFAULT_CLASS_NAMES = ["capped_tube", "glass_tube", "empty_well", "empty_cryo_well"]
TUBE_CLASSES = {"glass_tube", "capped_tube", "tube", "0", "1"}
EMPTY_WELL_CLASSES = {"empty_well", "empty_cryo_well", "well", "hole", "2", "3"}


def collect_images(path):
    """递归遍历目录（含子文件夹），收集所有后缀匹配的图像文件。"""
    p = Path(path)
    if p.is_file():
        return [p]
    if p.is_dir():
        images = []
        seen = set()
        for x in sorted(p.rglob("*")):
            if not x.is_file() or x.suffix.lower() not in IMAGE_SUFFIXES:
                continue
            resolved = str(x.resolve())
            if resolved in seen:
                continue
            seen.add(resolved)
            images.append(x)
        return images
    raise FileNotFoundError(str(p))


def dataset_dirs(dataset):
    root = Path(dataset)
    return {
        "root": root,
        "train_images": root / "images" / "train",
        "val_images": root / "images" / "val",
        "train_labels": root / "labels" / "train",
        "val_labels": root / "labels" / "val",
    }


def write_data_yaml(dataset):
    root = Path(dataset).resolve()
    names_repr = "[" + ", ".join("'{}'".format(n) for n in DEFAULT_CLASS_NAMES) + "]"
    text = (
        "path: {}\n"
        "train: images/train\n"
        "val: images/val\n"
        "nc: {}\n"
        "names: {}\n".format(str(root).replace("\\", "/"),
                             len(DEFAULT_CLASS_NAMES), names_repr)
    )
    (root / "data.yaml").write_text(text, encoding="utf-8")
    print("已生成 data.yaml: {}".format(root / "data.yaml"))


def parse_data_yaml_text(text):
    """宽松解析 Roboflow 导出的 data.yaml，返回 (nc, names)。"""
    nc = None
    names = None
    in_names_block = False
    for raw in text.splitlines():
        s = raw.strip()
        if s.startswith("names:"):
            val = s[len("names:"):].strip()
            if val.startswith("["):
                inner = val.strip("[]")
                names = [x.strip().strip("'\"") for x in inner.split(",") if x.strip()]
                in_names_block = False
            else:
                names = []
                in_names_block = bool(val == "" or val == ":")
            continue
        if in_names_block:
            if s.startswith("-"):
                names.append(s.lstrip("-").strip().strip("'\""))
            else:
                in_names_block = False
        if s.startswith("nc:"):
            try:
                nc = int(s[len("nc:"):].strip())
            except ValueError:
                pass
    return nc, names


def _find_split_dirs(root):
    """在 Roboflow 导出的根目录（zip/文件夹）里找 train/valid/test 划分目录。"""
    found = []
    for name in ("train", "valid", "test", "val"):
        p = root / name
        if p.is_dir():
            found.append((name, p))
    return found


def _collect_split_files(split_dir):
    """递归收集 split 目录里图片和同名标签，返回 (stem -> path, stem -> label)。"""
    image_map = {}
    label_map = {}
    for p in sorted(split_dir.rglob("*")):
        if not p.is_file():
            continue
        if p.suffix.lower() in IMAGE_SUFFIXES:
            image_map.setdefault(p.stem, p)
        elif p.suffix.lower() == ".txt" and p.stem.lower() != "classes":
            label_map.setdefault(p.stem, p)
    return image_map, label_map


def _unique_dest(dest_dir, name):
    """同名冲突时在扩展名前追加序号，避免覆盖已有数据。"""
    dest = dest_dir / name
    if not dest.exists():
        return dest, dest.stem
    stem, ext = dest.stem, dest.suffix
    for i in range(2, 1000):
        candidate = dest_dir / "{}_{}{}".format(stem, i, ext)
        if not candidate.exists():
            return candidate, "{}_{}".format(stem, i)
    raise RuntimeError("无法为 {} 找到不冲突的目标文件名".format(name))


def import_roboflow(source, dataset):
    """把 Roboflow 导出的 zip 或文件夹导入到我们标准的数据集目录结构。

    - train/valid/test 均被收集；valid 和 test 都并入 val（Ultralytics 用 val 做验证）
    - 类别信息从 Roboflow 的 data.yaml 解析；没有则按标签里最大 class_id 生成
    - 同名文件冲突时追加 _2、_3 序号，绝不覆盖
    """
    source = Path(source)
    if not source.exists():
        raise FileNotFoundError("Roboflow 数据不存在: {}".format(source))

    dataset_root = Path(dataset).resolve()
    dataset_root.mkdir(parents=True, exist_ok=True)

    if source.is_file() and source.suffix.lower() == ".zip":
        tmp_root = Path(dataset_root / "_roboflow_tmp")
        if tmp_root.exists():
            shutil.rmtree(str(tmp_root))
        tmp_root.mkdir(parents=True)
        try:
            import zipfile
            with zipfile.ZipFile(str(source)) as zf:
                zf.extractall(str(tmp_root))
            import_roboflow(tmp_root, dataset)
        finally:
            shutil.rmtree(str(tmp_root), ignore_errors=True)
        return
    if not source.is_dir():
        raise ValueError("--roboflow 必须是 .zip 文件或解压后的文件夹")

    split_dirs = _find_split_dirs(source)
    if not split_dirs:
        raise FileNotFoundError(
            "在 {} 里没找到 train/valid/test 目录，请确认是 Roboflow YOLO 导出格式".format(source))

    nc, names = None, None
    yaml_candidates = list(source.glob("data.yaml")) or list(source.rglob("data.yaml"))
    if yaml_candidates:
        nc, names = parse_data_yaml_text(
            yaml_candidates[0].read_text(encoding="utf-8", errors="ignore"))

    split_map = {"train": "train", "valid": "val", "val": "val", "test": "val"}
    dirs = dataset_dirs(dataset)
    for d in (dirs["train_images"], dirs["val_images"],
              dirs["train_labels"], dirs["val_labels"]):
        d.mkdir(parents=True, exist_ok=True)

    dest_dirs = {"train": dirs["train_images"], "val": dirs["val_images"]}
    dest_label_dirs = {"train": dirs["train_labels"], "val": dirs["val_labels"]}

    total_copied = 0
    skipped = []
    max_class_id = -1
    for split_name, split_dir in split_dirs:
        dest_split = split_map[split_name]
        image_map, label_map = _collect_split_files(split_dir)
        for stem, img_path in image_map.items():
            lbl_path = label_map.get(stem)
            if lbl_path is None:
                skipped.append("{}/{}".format(split_name, img_path.name))
                continue
            new_img, new_stem = _unique_dest(dest_dirs[dest_split], img_path.name)
            shutil.copy2(str(img_path), str(new_img))
            shutil.copy2(str(lbl_path), str(dest_label_dirs[dest_split] / (new_stem + ".txt")))
            try:
                for ln in lbl_path.read_text(encoding="utf-8", errors="ignore").splitlines():
                    parts = ln.strip().split()
                    if parts:
                        max_class_id = max(max_class_id, int(parts[0]))
            except (ValueError, IndexError):
                pass
            total_copied += 1

    if names is None and max_class_id >= 0:
        n = (nc if nc is not None else max_class_id + 1)
        names = ["class_{}".format(i) for i in range(n)]
    if names is None or max_class_id < len(DEFAULT_CLASS_NAMES):
        names = list(DEFAULT_CLASS_NAMES)
    nc = len(names)

    root_str = str(dataset_root).replace("\\", "/")
    names_repr = "[" + ", ".join("'{}'".format(n) for n in names) + "]"
    yaml_text = ("path: {}\ntrain: images/train\nval: images/val\n"
                 "nc: {}\nnames: {}\n".format(root_str, nc, names_repr))
    (dataset_root / "data.yaml").write_text(yaml_text, encoding="utf-8")

    print("导入完成: 共复制 {} 张图片和标签".format(total_copied))
    if skipped:
        print("以下 {} 张图片没有对应标签，已跳过:".format(len(skipped)))
        for s in skipped[:10]:
            print("  -", s)
    print("data.yaml 已写入: nc={}, names={}".format(nc, names))
    print("\n开始数据集校验……")
    validate_dataset(str(dataset_root))


def validate_dataset(dataset):
    """校验数据集结构、图片/标签配对和标签格式，返回统计与问题列表。"""
    dirs = dataset_dirs(dataset)
    stats = {}
    issues = []
    nc = None
    yaml_path = Path(dataset).resolve() / "data.yaml"
    if yaml_path.is_file():
        _, names = parse_data_yaml_text(
            yaml_path.read_text(encoding="utf-8", errors="ignore"))
        if names:
            nc = len(names)
    for split in ("train", "val"):
        img_dir = dirs[split + "_images"]
        lbl_dir = dirs[split + "_labels"]
        if not img_dir.is_dir():
            issues.append("[{}] 图片目录不存在: {}".format(split, img_dir))
            continue
        if not lbl_dir.is_dir():
            issues.append("[{}] 标签目录不存在: {}".format(split, lbl_dir))
            continue

        images = [p for p in img_dir.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES]
        label_names = {p.stem for p in lbl_dir.glob("*.txt")}
        image_names = {p.stem for p in images}
        orphan_labels = sorted(label_names - image_names)
        if orphan_labels:
            issues.append("[{}] {} 个标签没有对应图片: {}".format(
                split, len(orphan_labels), orphan_labels[:5]))

        n_boxes = 0
        empty_labels = []
        missing_labels = []
        bad_labels = []
        for img_path in images:
            lbl_path = lbl_dir / (img_path.stem + ".txt")
            if not lbl_path.is_file():
                missing_labels.append(img_path.name)
                continue
            lines = [ln.strip() for ln in
                     lbl_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
            if not lines:
                empty_labels.append(img_path.name)
                continue
            for ln_idx, ln in enumerate(lines, 1):
                parts = ln.split()
                if len(parts) != 5:
                    bad_labels.append("{}:{} 字段数={} (应为5)".format(
                        img_path.name, ln_idx, len(parts)))
                    continue
                try:
                    cls = int(parts[0])
                    vals = [float(x) for x in parts[1:]]
                except ValueError:
                    bad_labels.append("{}:{} 数值格式错误".format(img_path.name, ln_idx))
                    continue
                if cls < 0:
                    bad_labels.append("{}:{} 类别={} (不能为负)".format(
                        img_path.name, ln_idx, cls))
                elif nc is not None and cls >= nc:
                    bad_labels.append("{}:{} 类别={} 超出 data.yaml 的 nc={}".format(
                        img_path.name, ln_idx, cls, nc))
                if any(v <= 0.0 or v > 1.0 for v in vals):
                    bad_labels.append("{}:{} 坐标/尺寸超出 (0,1] 范围".format(
                        img_path.name, ln_idx))
                n_boxes += 1

        stats[split] = {
            "images": len(images),
            "boxes": n_boxes,
            "empty_labels": empty_labels,
            "missing_labels": missing_labels,
            "bad_labels": bad_labels,
        }
        if missing_labels:
            issues.append("[{}] {} 张图片没有标签文件".format(split, len(missing_labels)))
        if empty_labels:
            issues.append("[{}] {} 个标签为空（将被忽略）: {}".format(
                split, len(empty_labels), empty_labels[:5]))
        bad_count = len(bad_labels)
        if bad_count:
            issues.append("[{}] {} 条标签格式异常（前5条）: {}".format(
                split, bad_count, bad_labels[:5]))

    print("=" * 60)
    for split in ("train", "val"):
        if split in stats:
            s = stats[split]
            print("[{}] 图片 {} 张, 标注框 {} 个, 空标签 {}".format(
                split, s["images"], s["boxes"], len(s["empty_labels"])))
    print("=" * 60)
    if issues:
        print("发现 {} 个问题:".format(len(issues)))
        for item in issues:
            print("  - {}".format(item))
    else:
        print("数据集校验通过。")
    return stats, issues


def require_ultralytics():
    try:
        from ultralytics import YOLO
        return YOLO
    except ImportError:
        print("未安装 ultralytics，请先安装：")
        print("  {} -m pip install ultralytics".format(sys.executable))
        raise


def _class_name(detection):
    return str(detection.get("class_name", "")).strip().lower()


def _is_tube_detection(detection):
    return _class_name(detection) in TUBE_CLASSES


def _is_empty_well_detection(detection):
    return _class_name(detection) in EMPTY_WELL_CLASSES


def _is_well_detection(detection):
    return _is_tube_detection(detection) or _is_empty_well_detection(detection)


def _box_iou(a, b):
    width = max(0.0, min(a["x2"], b["x2"]) - max(a["x1"], b["x1"]))
    height = max(0.0, min(a["y2"], b["y2"]) - max(a["y1"], b["y1"]))
    intersection = width * height
    area_a = (a["x2"] - a["x1"]) * (a["y2"] - a["y1"])
    area_b = (b["x2"] - b["x1"]) * (b["y2"] - b["y1"])
    union = area_a + area_b - intersection
    return intersection / union if union > 0.0 else 0.0


def _same_well(a, b):
    """判断两个不同类别的框是否只是同一个孔的重复响应。"""
    width = max(0.0, min(a["x2"], b["x2"]) - max(a["x1"], b["x1"]))
    height = max(0.0, min(a["y2"], b["y2"]) - max(a["y1"], b["y1"]))
    intersection = width * height
    area_a = (a["x2"] - a["x1"]) * (a["y2"] - a["y1"])
    area_b = (b["x2"] - b["x1"]) * (b["y2"] - b["y1"])
    containment = intersection / min(area_a, area_b) if min(area_a, area_b) > 0 else 0.0
    iou = _box_iou(a, b)
    center_distance = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
    nearby_centers = center_distance <= 0.35 * min(a["radius"], b["radius"])
    return iou >= 0.35 or containment >= 0.65 or nearby_centers


def remove_duplicate_wells(detections):
    """去除 YOLO 类别间 NMS 遗留的重复孔。

    Ultralytics 默认按类别做 NMS，因此同一个试管孔可能同时留下
    glass_tube 和低置信度 empty_well。物理上同一孔只能有一个状态；
    这里优先保留试管，同类冲突保留置信度更高的框。
    """
    if len(detections) < 2:
        return detections

    def priority(d):
        semantic_rank = 2 if _is_tube_detection(d) else (
            1 if _is_empty_well_detection(d) else 0)
        area = (float(d["x2"]) - float(d["x1"])) * (float(d["y2"]) - float(d["y1"]))
        return (semantic_rank, float(d.get("confidence", 0.0)), area)

    ranked = sorted(detections, key=priority, reverse=True)
    kept = []
    for detection in ranked:
        if not any(_same_well(detection, existing) for existing in kept):
            kept.append(detection)
    return kept


def load_kit_models(path):
    """读取盒型参数；文件缺失时返回空列表，避免破坏旧推理流程。"""
    p = Path(path)
    if not p.is_file():
        return []
    with p.open("r", encoding="utf-8") as f:
        data = json.load(f)
    models = data.get("kit_models", [])
    if not isinstance(models, list):
        raise ValueError("kit_models.json 中的 kit_models 必须是列表")
    for model in models:
        for key in ("kit_id", "rows", "cols"):
            if key not in model:
                raise ValueError("试剂盒型号缺少字段: {}".format(key))
        if int(model["rows"]) < 1 or int(model["cols"]) < 1:
            raise ValueError("试剂盒行列数必须大于 0")
    return models


def load_robot_calibration(path):
    """可选像素->机械臂标定；当前没有标定数据时返回 None。"""
    p = Path(path)
    if not p.is_file():
        return None
    with p.open("r", encoding="utf-8") as f:
        calibration = json.load(f)
    homography = calibration.get("homography")
    if not homography:
        return None
    matrix = np.asarray(homography, dtype=float)
    if matrix.shape != (3, 3) or abs(float(np.linalg.det(matrix))) < 1e-12:
        raise ValueError("robot_calibration.json 的 homography 必须是可逆 3x3 矩阵")
    return calibration


def robot_calibration_path(kit_json_path):
    """读取 kit_models.json 中引用的标定文件路径；没有引用时返回 None。"""
    p = Path(kit_json_path)
    if not p.is_file():
        return None
    with p.open("r", encoding="utf-8") as f:
        data = json.load(f)
    reference = data.get("robot_calibration_file")
    if not reference:
        return None
    return str((p.parent / str(reference)).resolve())


def _apply_robot_calibration(point, calibration):
    if calibration is None or point is None:
        return None
    matrix = np.asarray(calibration["homography"], dtype=float)
    x, y = float(point[0]), float(point[1])
    vec = matrix @ np.array([x, y, 1.0], dtype=float)
    if abs(vec[2]) < 1e-12:
        return None
    return [round(float(vec[0] / vec[2]), 2), round(float(vec[1] / vec[2]), 2)]


def _nearest_neighbor_pitch(points):
    """用最近邻距离估计像素尺度下的孔距。"""
    if len(points) < 2:
        return 0.0
    distances = []
    for i, point in enumerate(points):
        candidates = [float(np.hypot(*(other - point)))
                      for j, other in enumerate(points) if j != i]
        candidates = [d for d in candidates if d > 1e-6]
        if candidates:
            distances.append(min(candidates))
    return float(np.median(distances)) if distances else 0.0


def _unique_directions(points, pitch):
    """从相邻孔中心向量中提取少量候选网格轴。"""
    if pitch <= 3.0:
        return []
    groups = {}
    count = len(points)
    for i in range(count):
        dx = points[i + 1:, 0] - points[i, 0]
        dy = points[i + 1:, 1] - points[i, 1]
        dist = np.hypot(dx, dy)
        mask = (dist >= max(3.0, 0.55 * pitch)) & (dist <= 2.2 * pitch)
        for vx, vy, length in zip(dx[mask], dy[mask], dist[mask]):
            angle = math.degrees(math.atan2(float(vy), float(vx))) % 180.0
            key = (int(round(angle / 5.0)) % 36,
                   int(round(float(length) / max(1.0, 0.08 * pitch))))
            groups.setdefault(key, []).append((float(vx), float(vy)))
    ranked = sorted(groups.items(), key=lambda item: len(item[1]), reverse=True)
    return [np.asarray(vectors[0], dtype=float) for _, vectors in ranked[:24]]


def _nearest_neighbor_axis_candidates(points, pitch):
    """从最近邻孔距向量里投票出近似正交的网格轴。

    旧实现会把对角方向也当成可用基向量，方形孔阵因此可能拟合出 45 度
    的假网格。孔阵的真实相邻孔几乎总是沿两条正交轴，所以这里只保留
    最近邻距离附近的向量做方向统计。
    """
    if pitch <= 3.0 or len(points) < 4:
        return []
    diff = points[None, :, :] - points[:, None, :]
    distances = np.hypot(diff[:, :, 0], diff[:, :, 1])
    lower, upper = 0.72 * pitch, 1.35 * pitch
    rows, cols = np.where((distances >= lower) & (distances <= upper))
    if len(rows) == 0:
        return []

    vectors = []
    for i, j in zip(rows, cols):
        if j <= i:
            continue
        vx, vy = float(points[j, 0] - points[i, 0]), float(points[j, 1] - points[i, 1])
        length = float(np.hypot(vx, vy))
        angle = math.degrees(math.atan2(vy, vx)) % 180.0
        vectors.append((angle, length, vx, vy))

    # 相邻孔的方向在 0~180 度内等价；先统计直方图，再把邻近方向合并。
    histogram = np.zeros(180, dtype=float)
    for angle, *_ in vectors:
        histogram[int(round(angle)) % 180] += 1.0
    histogram = np.convolve(histogram, np.ones(7), mode="same")
    order = np.argsort(histogram)[::-1]
    selected_bins = []
    for angle_bin in order:
        if histogram[angle_bin] <= 0:
            break
        if all(min(abs(int(angle_bin) - selected), 180 - abs(int(angle_bin) - selected)) >= 8
               for selected in selected_bins):
            selected_bins.append(int(angle_bin))
        if len(selected_bins) >= 12:
            break

    directions = []
    for angle_bin in selected_bins:
        selected_vectors = []
        for angle, length, vx, vy in vectors:
            delta = abs(angle - angle_bin)
            delta = min(delta, 180.0 - delta)
            if delta <= 5.0:
                selected_vectors.append((angle, length, vx, vy))
        if not selected_vectors:
            continue
        doubled = np.asarray([math.radians(angle * 2.0)
                              for angle, *_ in selected_vectors])
        mean_angle = math.degrees(math.atan2(float(np.mean(np.sin(doubled))),
                                             float(np.mean(np.cos(doubled))))) / 2.0
        mean_angle %= 180.0
        mean_length = float(np.mean([length for _, length, _, _ in selected_vectors]))
        directions.append((mean_angle, mean_length, len(selected_vectors)))

    candidates = []
    for i, (u_angle, u_length, u_count) in enumerate(directions):
        if u_length < 3.0:
            continue
        for v_angle, v_length, v_count in directions[i + 1:]:
            if v_length < 3.0:
                continue
            angle = abs(u_angle - v_angle)
            angle = min(angle, 180.0 - angle)
            if 75.0 <= angle <= 105.0:
                vector = (np.asarray([math.cos(math.radians(u_angle)) * u_length,
                                      math.sin(math.radians(u_angle)) * u_length]),
                          np.asarray([math.cos(math.radians(v_angle)) * v_length,
                                      math.sin(math.radians(v_angle)) * v_length]))
                support = min(u_count, v_count)
                candidates.append((support, vector))
    candidates.sort(key=lambda item: (-item[0], item[1][0][0], item[1][1][0]))
    return [vector for _, vector in candidates[:16]]


def _score_lattice_candidate(points, basis, origin, integer_tol=0.30):
    """评估一组基向量能否把检测结果解释成规则网格。"""
    u, v = basis
    determinant = float(u[0] * v[1] - u[1] * v[0])
    if abs(determinant) < 1e-6:
        return None
    matrix = np.asarray([[u[0], v[0]], [u[1], v[1]]], dtype=float)
    relative = points - np.asarray(origin, dtype=float)
    try:
        coefficients = np.linalg.solve(matrix, relative.T).T
    except np.linalg.LinAlgError:
        return None
    rounded = np.rint(coefficients)
    error = np.abs(coefficients - rounded)
    mask = np.all(error <= integer_tol, axis=1)
    if int(mask.sum()) < 3:
        return None

    cell_to_index = {}
    for idx in np.flatnonzero(mask):
        cell = (int(rounded[idx, 0]), int(rounded[idx, 1]))
        predicted = origin + cell[0] * u + cell[1] * v
        distance = float(np.hypot(*(points[idx] - predicted)))
        old = cell_to_index.get(cell)
        if old is None or distance < old[1]:
            cell_to_index[cell] = (int(idx), distance)
    if not cell_to_index:
        return None
    cells = np.asarray(sorted(cell_to_index), dtype=float)
    residual = float(np.mean([item[1] for item in cell_to_index.values()]))
    return {
        "basis": [np.asarray(u, dtype=float), np.asarray(v, dtype=float)],
        "origin": np.asarray(origin, dtype=float),
        "cells": cells,
        "matched_indices": [item[0] for item in cell_to_index.values()],
        "score": float(len(cells) - residual * 10.0),
        "residual": residual,
    }


def _estimate_lattice_candidates(points):
    """用相邻孔向量和整数格点一致性做小规模 RANSAC。"""
    if len(points) < 4:
        return []
    pitch = _nearest_neighbor_pitch(points)
    pairs = _nearest_neighbor_axis_candidates(points, pitch)

    if len(points) <= 48:
        origins = points
    else:
        step = max(1, len(points) // 48)
        origins = points[::step]

    candidates = []
    for u, v in pairs:
        for origin in origins:
            candidate = _score_lattice_candidate(points, (u, v), origin)
            if candidate is not None:
                candidates.append(candidate)
    candidates.sort(key=lambda item: item["score"], reverse=True)
    return candidates[:16]


def _match_points_to_detections(slot_points, detections, threshold):
    """一对一匹配网格槽位和检测中心，避免多个孔抢同一个框。"""
    if len(slot_points) == 0 or len(detections) == 0:
        return {}
    detection_points = np.asarray([[d["x"], d["y"]] for d in detections], dtype=float)
    pairs = []
    for slot_idx, slot in enumerate(slot_points):
        distances = np.hypot(detection_points[:, 0] - slot[0],
                             detection_points[:, 1] - slot[1])
        for det_idx in np.where(distances <= threshold)[0]:
            pairs.append((float(distances[det_idx]), slot_idx, int(det_idx)))
    pairs.sort()
    slot_to_detection = {}
    used_detections = set()
    for _, slot_idx, det_idx in pairs:
        if slot_idx in slot_to_detection or det_idx in used_detections:
            continue
        slot_to_detection[slot_idx] = det_idx
        used_detections.add(det_idx)
    return slot_to_detection


def _grid_fit_score(match_count, rows, cols, residual_ratio):
    """用覆盖率约束盒型尺寸，避免更大盒型靠边缘假点获胜。"""
    coverage = float(match_count) / float(rows * cols)
    return float(match_count) * coverage - float(residual_ratio) * 2.0


def _evaluate_grid_fit(points, detections, candidate, rows, cols, threshold):
    """把候选基向量映射到已知行列数，选择匹配孔最多的姿态和偏移。"""
    if candidate is None:
        return None
    best = None
    for row_axis, col_axis in ((0, 1), (1, 0)):
        row_vec = candidate["basis"][row_axis]
        col_vec = candidate["basis"][col_axis]
        row_values = candidate["cells"][:, row_axis]
        col_values = candidate["cells"][:, col_axis]
        row_span = int(round(row_values.max() - row_values.min())) + 1
        col_span = int(round(col_values.max() - col_values.min())) + 1
        if row_span > rows or col_span > cols:
            continue
        for row_offset in range(rows - row_span + 1):
            for col_offset in range(cols - col_span + 1):
                slot_points = []
                for r in range(rows):
                    for c in range(cols):
                        row_value = r - row_offset + float(row_values.min())
                        col_value = c - col_offset + float(col_values.min())
                        point = candidate["origin"] + row_value * row_vec + col_value * col_vec
                        slot_points.append(point)
                slot_points = np.asarray(slot_points, dtype=float)
                matches = _match_points_to_detections(slot_points, detections, threshold)
                if not matches:
                    continue
                distances = [float(np.hypot(detections[d]["x"] - slot_points[s, 0],
                                             detections[d]["y"] - slot_points[s, 1]))
                             for s, d in matches.items()]
                residual = float(np.mean(distances) / max(1.0, threshold))
                score = _grid_fit_score(len(matches), rows, cols, residual)
                if best is None or score > best["score"]:
                    best = {
                        "rows": rows,
                        "cols": cols,
                        "row_axis": row_axis,
                        "col_axis": col_axis,
                        "row_offset": row_offset,
                        "col_offset": col_offset,
                        "slot_points": slot_points,
                        "matches": matches,
                        "score": float(score),
                        "residual": residual,
                        "candidate": candidate,
                    }
    return best


def _refine_grid_transform(fit, detections, threshold):
    """用已匹配的孔中心拟合 (row, col) -> 像素坐标 的仿射变换。"""
    if fit is None or len(fit["matches"]) < 3:
        return fit
    src, dst = [], []
    rows, cols = fit["rows"], fit["cols"]
    for slot_idx, det_idx in fit["matches"].items():
        r, c = divmod(slot_idx, cols)
        src.append([float(r), float(c)])
        dst.append([float(detections[det_idx]["x"]), float(detections[det_idx]["y"])])
    transform, inliers = cv2.estimateAffine2D(
        np.asarray(src, dtype=np.float32), np.asarray(dst, dtype=np.float32),
        method=cv2.RANSAC, ransacReprojThreshold=max(2.0, threshold * 0.5),
        maxIters=1000)
    if transform is None or int(np.sum(inliers)) < 3:
        return fit
    slots = np.asarray([[float(r), float(c)] for r in range(rows) for c in range(cols)],
                       dtype=np.float32)
    homogeneous = np.column_stack([slots, np.ones(len(slots), dtype=np.float32)])
    refined_points = homogeneous @ transform.T
    refined_matches = _match_points_to_detections(refined_points, detections, threshold)
    if len(refined_matches) < len(fit["matches"]):
        return fit
    distances = [float(np.hypot(detections[d]["x"] - refined_points[s, 0],
                                 detections[d]["y"] - refined_points[s, 1]))
                 for s, d in refined_matches.items()]
    residual = float(np.mean(distances) / max(1.0, threshold))
    score = _grid_fit_score(len(refined_matches), rows, cols, residual)
    if score < fit["score"]:
        return fit
    fit["slot_points"] = refined_points
    fit["matches"] = refined_matches
    fit["residual"] = residual
    fit["score"] = float(score)
    fit["transform"] = transform.astype(float).tolist()
    return fit


def _canonicalize_grid_orientation(fit):
    """按图像坐标统一孔阵编号方向。

    不改变匹配到的检测框，只把 (row, col) 重排成第 1 行靠上、
    第 1 列靠左，避免同一个盒型因起点/轴向不同而左右翻转。
    """
    if fit is None:
        return fit
    rows, cols = int(fit["rows"]), int(fit["cols"])
    slot_points = np.asarray(fit["slot_points"], dtype=float).reshape(rows, cols, 2)
    flip_rows = rows > 1 and float(slot_points[0, :, 1].mean()) > float(
        slot_points[-1, :, 1].mean())
    flip_cols = cols > 1 and float(slot_points[:, 0, 0].mean()) > float(
        slot_points[:, -1, 0].mean())
    if not flip_rows and not flip_cols:
        return fit

    old_matches = fit["matches"]
    new_matches = {}
    for old_idx, det_idx in old_matches.items():
        row, col = divmod(int(old_idx), cols)
        if flip_rows:
            row = rows - 1 - row
        if flip_cols:
            col = cols - 1 - col
        new_matches[row * cols + col] = det_idx

    if flip_rows:
        slot_points = slot_points[::-1, :, :]
    if flip_cols:
        slot_points = slot_points[:, ::-1, :]
    fit["slot_points"] = slot_points.reshape(-1, 2)
    fit["matches"] = new_matches
    return fit


def _classify_blue_well_appearance(image, center, radius):
    """用孔心外观补全漏检孔；只处理证据很强的情况。

    YOLO 负责定位和分类。这里不替代 YOLO，只在强网格拟合后为没有检测的
    槽位提供颜色证据，防止真实的空孔被保守地标成 unassigned。
    """
    if image is None or image.ndim < 2:
        return None
    cx, cy = float(center[0]), float(center[1])
    sample_radius = max(8.0, float(radius) * 0.72)
    x0, x1 = int(cx - sample_radius), int(cx + sample_radius)
    y0, y1 = int(cy - sample_radius), int(cy + sample_radius)
    h, w = image.shape[:2]
    if x1 <= x0 + 2 or y1 <= y0 + 2 or x0 < 0 or y0 < 0 or x1 > w or y1 > h:
        return None
    patch = image[y0:y1, x0:x1]
    if patch.size == 0:
        return None
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    hue, saturation, value = cv2.split(hsv)
    blue_mask = ((hue >= 90) & (hue <= 135) &
                 (saturation >= 70) & (value >= 40))
    white_mask = ((saturation <= 80) & (value >= 150))
    blue_ratio = float(np.mean(blue_mask))
    white_ratio = float(np.mean(white_mask))

    if blue_ratio >= 0.70 and white_ratio <= 0.10:
        return {"state": "empty", "confidence": 0.5 + 0.5 * blue_ratio,
                "blue_ratio": blue_ratio, "white_ratio": white_ratio}
    if white_ratio >= 0.25 and blue_ratio <= 0.45:
        return {"state": "occupied", "confidence": 0.5 + 0.5 * white_ratio,
                "blue_ratio": blue_ratio, "white_ratio": white_ratio}
    return {"state": None, "confidence": 0.0,
            "blue_ratio": blue_ratio, "white_ratio": white_ratio}


def build_grid_result(detections, kit_json_path, image_size=None,
                      robot_calibration=None, image=None):
    """把 YOLO 检测结果整理成带 slot_id 的完整孔阵。"""
    calibration_file = robot_calibration_path(kit_json_path)
    if robot_calibration is None and calibration_file:
        robot_calibration = load_robot_calibration(calibration_file)
    well_detections = [d for d in detections if _is_well_detection(d)]
    tube_detections = [d for d in detections if _is_tube_detection(d)]
    result = {
        "kit_id": None,
        "rows": None,
        "cols": None,
        "grid_wells": [],
        "tubes": [],
        "empty_wells": [],
        "unassigned_tubes": [],
        "detections": detections,
        "center_points": extract_center_points(detections),
        "image_size": image_size,
        "robot_calibration_file": calibration_file,
    }
    if not well_detections:
        result["unassigned_tubes"] = tube_detections
        return result

    kit_models = load_kit_models(kit_json_path)
    if not kit_models:
        result["unassigned_tubes"] = tube_detections
        return result

    # 轴估计只用高置信度点，避免边缘反光/低分假孔把跨度撑大；
    # 后续槽位匹配仍使用全部检测点，低置信度的真实孔不会丢。
    lattice_detections = [d for d in well_detections
                          if float(d.get("confidence", 0.0)) >= 0.5]
    if len(lattice_detections) < 12:
        lattice_detections = well_detections
    points = np.asarray([[d["x"], d["y"]] for d in lattice_detections], dtype=float)
    pitch = _nearest_neighbor_pitch(points)
    threshold = max(6.0, 0.55 * pitch)
    candidates = _estimate_lattice_candidates(points)
    best_fit = None
    for model in kit_models:
        rows, cols = int(model["rows"]), int(model["cols"])
        for candidate in candidates:
            fit = _evaluate_grid_fit(points, well_detections, candidate,
                                     rows, cols, threshold)
            if fit is None:
                continue
            if best_fit is None or fit["score"] > best_fit["score"]:
                best_fit = fit
                best_fit["model"] = model
    if best_fit is None:
        result["unassigned_tubes"] = tube_detections
        return result

    best_fit = _refine_grid_transform(best_fit, well_detections, threshold)
    best_fit = _canonicalize_grid_orientation(best_fit)
    rows, cols = best_fit["rows"], best_fit["cols"]
    matches = best_fit["matches"]
    radii = [float(d.get("radius", 0.0)) for d in well_detections if d.get("radius")]
    default_radius = float(np.median(radii)) if radii else 0.0
    grid_wells = []
    for slot_idx, point in enumerate(best_fit["slot_points"]):
        row, col = divmod(slot_idx, cols)
        det_idx = matches.get(slot_idx)
        detection = well_detections[det_idx] if det_idx is not None else None
        if detection is None:
            appearance = _classify_blue_well_appearance(image, point, default_radius)
            matched_ratio = len(matches) / max(1, rows * cols)
            fit_is_strong = matched_ratio >= 0.30 and best_fit["residual"] <= 0.20
            inferred_state = appearance.get("state") if fit_is_strong else None
            if inferred_state:
                state = inferred_state
                confidence = float(appearance["confidence"])
            else:
                state = "unassigned"
                confidence = 0.0
            radius = default_radius
            class_name = None
            appearance_state = inferred_state
            appearance_confidence = (round(float(appearance["confidence"]), 4)
                                     if appearance else 0.0)
            blue_ratio = (round(float(appearance["blue_ratio"]), 4)
                          if appearance else None)
            white_ratio = (round(float(appearance["white_ratio"]), 4)
                           if appearance else None)
        elif _is_tube_detection(detection):
            state = "occupied"
            confidence = float(detection.get("confidence", 0.0))
            radius = float(detection.get("radius", default_radius))
            class_name = detection.get("class_name")
            appearance_state = state
            appearance_confidence = confidence
            blue_ratio = None
            white_ratio = None
        elif _is_empty_well_detection(detection):
            state = "empty"
            confidence = float(detection.get("confidence", 0.0))
            radius = float(detection.get("radius", default_radius))
            class_name = detection.get("class_name")
            appearance_state = state
            appearance_confidence = confidence
            blue_ratio = None
            white_ratio = None
        else:
            state = "unassigned"
            confidence = float(detection.get("confidence", 0.0))
            radius = float(detection.get("radius", default_radius))
            class_name = detection.get("class_name")
            appearance_state = None
            appearance_confidence = 0.0
            blue_ratio = None
            white_ratio = None
        pixel_xy = [round(float(point[0]), 2), round(float(point[1]), 2)]
        well = {
            "slot_id": "r{:02d}c{:02d}".format(row + 1, col + 1),
            "row": row + 1,
            "col": col + 1,
            "cx": pixel_xy[0],
            "cy": pixel_xy[1],
            "radius": round(radius, 2),
            "state": state,
            "inferred": detection is None and state != "unassigned",
            "confidence": round(confidence, 4),
            "class_name": class_name,
            "appearance_state": appearance_state,
            "appearance_confidence": appearance_confidence,
            "appearance_blue_ratio": blue_ratio,
            "appearance_white_ratio": white_ratio,
            "pixel_xy": pixel_xy,
            "robot_xy": _apply_robot_calibration(pixel_xy, robot_calibration),
        }
        grid_wells.append(well)
        if detection is not None:
            detection["slot_id"] = well["slot_id"]
            detection["state"] = state

    assigned_detection_ids = {id(well_detections[idx]) for idx in matches.values()}
    unassigned_tubes = [d for d in tube_detections if id(d) not in assigned_detection_ids]
    tubes = [well for well in grid_wells if well["state"] == "occupied"]
    empty_wells = [well for well in grid_wells if well["state"] == "empty"]
    result.update({
        "kit_id": best_fit["model"]["kit_id"],
        "rows": rows,
        "cols": cols,
        "grid_wells": grid_wells,
        "tubes": tubes,
        "empty_wells": empty_wells,
        "unassigned_tubes": unassigned_tubes,
        "fit": {
            "matched_slots": len(matches),
            "total_slots": rows * cols,
            "pixel_pitch_estimate": round(pitch, 2),
            "match_threshold_px": round(threshold, 2),
            "residual_ratio": round(best_fit["residual"], 4),
            "score": round(best_fit["score"], 4),
            "robot_calibration_file": calibration_file,
            "robot_calibration_applied": robot_calibration is not None,
        },
    })
    return result


def train_model(dataset, model_name, epochs, imgsz, batch, device, workers,
                run_name="grid_v1"):
    YOLO = require_ultralytics()
    data_yaml = Path(dataset).resolve() / "data.yaml"
    if not data_yaml.is_file():
        write_data_yaml(dataset)
    model = YOLO(model_name)
    model.train(
        data=str(data_yaml),
        epochs=epochs,
        imgsz=imgsz,
        batch=batch,
        device=device,
        workers=workers,
        project=str(Path(dataset).resolve() / "runs"),
        name=run_name,
        pretrained=True,
        patience=30,
        cache=False,
        # 数据增强：网络图片光照/角度/背景多样，适度增强有助泛化。
        degrees=5.0,
        translate=0.05,
        scale=0.25,
        fliplr=0.5,
        flipud=0.0,
        hsv_h=0.0,   # 试管无色，不做色相偏移
        hsv_s=0.4,
        hsv_v=0.4,
        mosaic=1.0,
        mixup=0.0,
        close_mosaic=10,
    )
    best = Path(dataset).resolve() / "runs" / run_name / "weights" / "best.pt"
    print("训练完成。最终权重: {}".format(best))


def tray_roi(width, height):
    """与旧算法保持一致的中央保守 ROI。"""
    x0 = int(round(0.05 * width))
    y0 = int(round(0.12 * height))
    x1 = int(round(0.95 * width))
    y1 = int(round(0.98 * height))
    return x0, y0, x1, y1


def imread_color(path):
    """读图并保证为 BGR 三通道，读取失败返回 None。"""
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if image is None:
        return None
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    return image


def run_detection(model, crop, x0, y0, x1, y1, imgsz, conf, iou, device, max_det):
    """对单帧（或 ROI 裁剪）推理，返回原图坐标系下已排序并编号的检测列表。

    坐标统一加上 ROI 偏移 (x0, y0)，与旧算法一致输出原图像素坐标。
    """
    results = model.predict(source=crop, imgsz=imgsz, conf=conf, iou=iou,
                            device=device, max_det=max_det, verbose=False)
    raw_names = getattr(model, "names", {})
    if isinstance(raw_names, dict):
        class_names = {int(k): str(v) for k, v in raw_names.items()}
    else:
        class_names = {i: str(name) for i, name in enumerate(raw_names)}
    detections = []
    if results:
        for box in results[0].boxes:
            xyxy = box.xyxy[0].cpu().numpy().tolist()
            score = float(box.conf[0].cpu().item())
            class_id = int(box.cls[0].cpu().item())
            bx0, by0, bx1, by1 = xyxy
            gx0, gy0 = bx0 + x0, by0 + y0
            gx1, gy1 = bx1 + x0, by1 + y0
            cx = (gx0 + gx1) / 2.0
            cy = (gy0 + gy1) / 2.0
            # 圆形试管取 min(宽,高)/2 作为半径，比均值更抗拉长框。
            radius = min(gx1 - gx0, gy1 - gy0) / 2.0
            detections.append({
                "class_id": class_id,
                "class_name": class_names.get(class_id, str(class_id)),
                "x1": round(gx0, 2), "y1": round(gy0, 2),
                "x2": round(gx1, 2), "y2": round(gy1, 2),
                "x": round(cx, 2), "y": round(cy, 2),
                "radius": round(radius, 2),
                "confidence": round(score, 4),
            })
    detections = remove_duplicate_wells(detections)
    # 与旧算法一致：按 y 再 x 排序，再编号，方便机械臂按格抓取（契约勿动）。
    detections.sort(key=lambda d: (d["y"], d["x"]))
    for idx, d in enumerate(detections, 1):
        d["id"] = idx
    return detections


def extract_center_points(detections):
    """提取各检测框中央点坐标（有几个框返回几个点）。

    返回轻量列表 [{"id": 1, "cx": ..., "cy": ...}, ...]，
    id 与排序沿用 predict 的 y→x 契约，可直接供机械臂/ROS 模块按格索引。
    """
    return [{"id": d["id"], "cx": d["x"], "cy": d["y"]}
            for d in detections]


def draw_detections(image, detections, roi=None, legacy_detections=None,
                    grid_result=None):
    if image.ndim == 2:
        canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    else:
        canvas = image.copy()
    if roi is not None:
        x0, y0, x1, y1 = roi
        cv2.rectangle(canvas, (x0, y0), (x1, y1), (255, 180, 0), 2)
    for d in detections:
        a = (int(round(d["x1"])), int(round(d["y1"])))
        b = (int(round(d["x2"])), int(round(d["y2"])))
        c = (int(round(d["x"])), int(round(d["y"])))
        cv2.rectangle(canvas, a, b, (0, 255, 0), 2)
        cv2.drawMarker(canvas, c, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        # 已进入孔阵的检测统一由下方 grid overlay 画 slot_id，避免同一孔重复标号。
        if grid_result is not None and d.get("slot_id"):
            continue
        label = d.get("slot_id") or str(d["id"])
        cv2.putText(canvas, "{} {:.2f}".format(label, d["confidence"]),
                    (a[0], max(20, a[1] - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 255), 2, cv2.LINE_AA)
    if grid_result is not None:
        state_colors = {
            "occupied": (0, 210, 0),
            "empty": (220, 220, 0),
            "unassigned": (220, 0, 220),
        }
        for well in grid_result.get("grid_wells", []):
            c = (int(round(well["cx"])), int(round(well["cy"])))
            r = max(6, int(round(well.get("radius", 0.0))))
            state = well.get("state", "unassigned")
            color = state_colors.get(state, (220, 0, 220))
            cv2.circle(canvas, c, r, color, 2)
            cv2.drawMarker(canvas, c, (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
            label = well.get("slot_id") or "{}{}".format(well.get("row"), well.get("col"))
            text = "{}:{}".format(label, state[0].upper() if state else "?")
            if well.get("inferred"):
                text += "*"
            position = (max(2, c[0] - r), max(18, c[1] - r - 5))
            cv2.putText(canvas, text, position, cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (255, 255, 255), 2, cv2.LINE_AA)
    if legacy_detections:
        for d in legacy_detections:
            c = (int(round(d["x"])), int(round(d["y"])))
            r = int(round(d["radius"]))
            cv2.circle(canvas, c, r, (255, 0, 255), 1)
    return canvas


def predict_model(input_path, output, weights, imgsz, conf, iou, device,
                  max_det, use_roi=False, compare=False,
                  kit_json_path=DEFAULT_KIT_JSON):
    YOLO = require_ultralytics()
    model = YOLO(weights)
    legacy = None
    if compare:
        import importlib.util
        script = Path(__file__).resolve().parent / LEGACY_SCRIPT
        if not script.is_file():
            raise FileNotFoundError("找不到旧算法文件: {}".format(script))
        spec = importlib.util.spec_from_file_location("legacy_tube_detector", str(script))
        legacy = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(legacy)

    out = Path(output)
    out.mkdir(parents=True, exist_ok=True)
    all_summary = []
    for src in collect_images(input_path):
        image = imread_color(src)
        if image is None:
            print("跳过无法读取: {}".format(src))
            continue
        h, w = image.shape[:2]
        if use_roi:
            x0, y0, x1, y1 = tray_roi(w, h)
        else:
            x0, y0, x1, y1 = 0, 0, w, h
        detections = run_detection(model, image[y0:y1, x0:x1], x0, y0, x1, y1,
                                   imgsz=imgsz, conf=conf, iou=iou,
                                   device=device, max_det=max_det)
        grid_result = build_grid_result(detections, kit_json_path,
                                        image_size=[w, h], image=image)
        center_points = extract_center_points(detections)

        legacy_dets = None
        if legacy is not None:
            _, _, legacy_dets = legacy.detect_tubes(image)

        annotated = draw_detections(image, detections,
                                    (x0, y0, x1, y1) if use_roi else None,
                                    legacy_dets, grid_result)
        cv2.imwrite(str(out / (src.stem + "_yolo标注.png")), annotated)
        with (out / (src.stem + "_yolo坐标.csv")).open(
                "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(
                f, fieldnames=["id", "class_id", "class_name", "x1", "y1",
                               "x2", "y2", "x", "y", "radius", "confidence",
                               "slot_id", "state"])
            writer.writeheader()
            writer.writerows(detections)
        tube_count = len(grid_result["tubes"])
        empty_count = len(grid_result["empty_wells"])
        record = {
            "image": str(src),
            "image_size": [w, h],
            "roi": [x0, y0, x1, y1],
            "count": len(detections),
            "tube_count": tube_count,
            "empty_well_count": empty_count,
            "detections": detections,
            "center_points": center_points,
        }
        record.update({
            "kit_id": grid_result["kit_id"],
            "rows": grid_result.get("rows"),
            "cols": grid_result.get("cols"),
            "grid_wells": grid_result["grid_wells"],
            "tubes": grid_result["tubes"],
            "empty_wells": grid_result["empty_wells"],
            "unassigned_tubes": grid_result["unassigned_tubes"],
            "fit": grid_result.get("fit"),
        })
        if legacy_dets is not None:
            record["legacy_count"] = len(legacy_dets)
        (out / (src.stem + "_yolo坐标.json")).write_text(
            json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
        all_summary.append({
            "image": src.name,
            "count": len(detections),
            "kit_id": grid_result["kit_id"],
            "rows": grid_result.get("rows"),
            "cols": grid_result.get("cols"),
            "tube_count": tube_count,
            "empty_well_count": empty_count,
        })
        msg = "{}: YOLO 检测到 {} 个目标（occupied {} / empty {}）".format(
            src.name, len(detections), tube_count, empty_count)
        if grid_result["kit_id"]:
            msg += "，盒型 {}".format(grid_result["kit_id"])
        if legacy_dets is not None:
            msg += "，旧算法检测到 {} 个".format(len(legacy_dets))
        print(msg)
    (out / "yolo汇总.json").write_text(
        json.dumps(all_summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print("\n结果已保存到: {}".format(out.resolve()))
    return all_summary


def detect_centers(input_path, weights, imgsz=640, conf=0.25, iou=0.45,
                   device="cpu", max_det=128, use_roi=False):
    """进程内接口：推理图片/目录，只返回各检测框中央点坐标，供其他模块使用。

    单张图片 -> [{"id": 1, "cx": ..., "cy": ...}, ...]  （扁平中心点列表）
    目录     -> [{"image": 路径, "count": 数量, "points": [...]}, ...]  （逐图分组）

    - 坐标为原图像素坐标（ROI 内检测已自动加回偏移）；
    - id 按 y 再 x 连续编号（机械臂按格抓取契约，勿动）；
    - 改写 ROS 时，每帧以单图模式调用，返回值即可作为消息数据源。
    """
    YOLO = require_ultralytics()
    model = YOLO(weights)

    def _infer_one(src):
        image = imread_color(src)
        if image is None:
            return None
        h, w = image.shape[:2]
        if use_roi:
            x0, y0, x1, y1 = tray_roi(w, h)
        else:
            x0, y0, x1, y1 = 0, 0, w, h
        detections = run_detection(model, image[y0:y1, x0:x1], x0, y0, x1, y1,
                                   imgsz=imgsz, conf=conf, iou=iou,
                                   device=device, max_det=max_det)
        return detections

    srcs = collect_images(input_path)
    if Path(input_path).is_file():
        detections = _infer_one(srcs[0])
        if detections is None:
            print("无法读取图片: {}".format(srcs[0]))
            return []
        return extract_center_points(detections)
    results = []
    for src in srcs:
        detections = _infer_one(src)
        if detections is None:
            print("跳过无法读取: {}".format(src))
            continue
        results.append({
            "image": str(src),
            "count": len(detections),
            "points": extract_center_points(detections),
        })
    return results


def detect_grid(image, weights, kit_json_path=DEFAULT_KIT_JSON,
                imgsz=640, conf=0.25, iou=0.45, device="cpu", max_det=128,
                use_roi=False, robot_calibration=None):
    """机械臂新流程主接口：返回带 slot_id 的完整孔阵结果。

    image 支持图片路径或 BGR ndarray。返回中的 grid_wells 覆盖匹配盒型的
    全部槽位； tubes 是 occupied 槽位，empty_wells 是可直接选择的空孔。
    """
    YOLO = require_ultralytics()
    model = YOLO(weights)
    if not isinstance(image, np.ndarray):
        image = imread_color(image)
    if image is None:
        raise ValueError("detect_grid 无法读取输入图像")
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

    h, w = image.shape[:2]
    if use_roi:
        x0, y0, x1, y1 = tray_roi(w, h)
    else:
        x0, y0, x1, y1 = 0, 0, w, h
    detections = run_detection(model, image[y0:y1, x0:x1], x0, y0, x1, y1,
                               imgsz=imgsz, conf=conf, iou=iou, device=device,
                               max_det=max_det)
    return build_grid_result(
        detections,
        kit_json_path=kit_json_path,
        image_size=[w, h],
        robot_calibration=robot_calibration,
        image=image,
    )


def export_model(weights, imgsz, device, half):
    YOLO = require_ultralytics()
    model = YOLO(weights)
    result = model.export(format="onnx", imgsz=imgsz, device=device, half=half,
                          simplify=False, dynamic=False)
    print("ONNX 导出完成: {}".format(result))


def main():
    parser = argparse.ArgumentParser(description="YOLO 试管检测（validate/train/predict/export）")
    parser.add_argument("--mode", choices=["import-roboflow", "validate", "train", "predict", "export"],
                        required=True)
    parser.add_argument("--roboflow", default="", help="Roboflow 导出的 .zip 或解压后的文件夹")
    parser.add_argument("--dataset", default=DEFAULT_DATASET, help="YOLO 数据集目录")
    parser.add_argument("--input", default=DEFAULT_INPUT, help="推理图片或目录")
    parser.add_argument("--output", default="检测结果yolo", help="推理输出目录")
    parser.add_argument("--weights", default="", help="best.pt 或 ONNX 权重")
    parser.add_argument("--kit-json", default=DEFAULT_KIT_JSON,
                        help="试剂盒物理参数 JSON；默认使用脚本同目录 kit_models.json")
    parser.add_argument("--model", default="yolo11n.pt", help="训练起始模型")
    parser.add_argument("--run-name", default="grid_v1",
                        help="训练输出子目录名，避免覆盖旧 best.pt")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=2)
    parser.add_argument("--workers", type=int, default=0, help="Windows 建议 0")
    parser.add_argument("--device", default="cpu", help="cpu、0 或 cuda:0")
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--iou", type=float, default=0.45)
    parser.add_argument("--max-det", type=int, default=128)
    parser.add_argument("--half", action="store_true", help="仅 CUDA/ONNX GPU 建议开启")
    parser.add_argument("--use-roi", action="store_true",
                        help="推理时裁剪中央 90%%x86%% ROI（与旧算法一致）")
    parser.add_argument("--compare", action="store_true",
                        help="同时运行旧腐蚀算法，在标注图上叠加对比")
    args = parser.parse_args()

    if args.mode == "import-roboflow":
        if not args.roboflow:
            parser.error("--mode import-roboflow 必须提供 --roboflow 路径")
        import_roboflow(args.roboflow, args.dataset)
    elif args.mode == "validate":
        validate_dataset(args.dataset)
    elif args.mode == "train":
        train_model(args.dataset, args.model, args.epochs, args.imgsz,
                    args.batch, args.device, args.workers, args.run_name)
    elif args.mode == "predict":
        if not args.weights:
            parser.error("--mode predict 必须提供 --weights best.pt")
        predict_model(args.input, args.output, args.weights, args.imgsz,
                      args.conf, args.iou, args.device, args.max_det,
                      args.use_roi, args.compare, args.kit_json)
    elif args.mode == "export":
        if not args.weights:
            parser.error("--mode export 必须提供 --weights best.pt")
        export_model(args.weights, args.imgsz, args.device, args.half)


if __name__ == "__main__":
    main()
