import cv2
import numpy as np
import math

# 画像をクリップ・パディングして二値化する
def preprocess_image(img_path: str, width: int = 600, height: int = 420) -> np.ndarray:
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"Image '{img_path}' not found.")
    h, w = img.shape
    # クリップ
    img = img[:height, :width]
    # パディング（白）
    pad_h = max(0, height - img.shape[0])
    pad_w = max(0, width - img.shape[1])
    if pad_h > 0 or pad_w > 0:
        img = cv2.copyMakeBorder(img, 0, pad_h, 0, pad_w, cv2.BORDER_CONSTANT, value=255)
    # 二値化（前景黒→白背景を反転して前景白）
    _, bin_img = cv2.threshold(img, 127, 255, cv2.THRESH_BINARY_INV)
    return bin_img

# スケルトン化を行う
def skeletonize_image(bin_img: np.ndarray) -> np.ndarray:
    try:
        # OpenCV ximgproc が利用可能なら使用
        from cv2.ximgproc import thinning
        skel = thinning(bin_img)
    except Exception:
        # scikit-image にフォールバック
        from skimage.morphology import skeletonize
        bin_bool = bin_img > 0
        skel_bool = skeletonize(bin_bool)
        skel = (skel_bool.astype(np.uint8) * 255)
    return skel

# スケルトンから単純な書き順を計画し、コマンド列を生成
def plan_commands(skel: np.ndarray) -> list[tuple]:
    ys, xs = np.where(skel > 0)
    coords = list(zip(xs.tolist(), ys.tolist()))
    commands: list[tuple] = []
    if coords:
        # 最初の点に移動してペンを下ろす
        start = coords[0]
        commands.append(('move', start[0], start[1]))
        commands.append(('down',))
        visited = {start}
        curr = start
        # 残り点を最近傍順に巡回
        while len(visited) < len(coords):
            dists = [((x-curr[0])**2 + (y-curr[1])**2, (x, y)) for (x, y) in coords if (x, y) not in visited]
            if not dists:
                break
            _, nxt = min(dists, key=lambda t: t[0])
            commands.append(('move', nxt[0], nxt[1]))
            visited.add(nxt)
            curr = nxt
        commands.append(('up',))
    return commands

def extract_skeleton_paths(skel: np.ndarray) -> list[list[tuple[int,int]]]:
    """
    スケルトン画像のピクセルをトレースして、分岐ごとのパスを抽出します。
    """
    ys, xs = np.where(skel > 0)
    coords = set(zip(xs.tolist(), ys.tolist()))
    # 隣接リスト構築
    adj = {}
    for x, y in coords:
        neighbors = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                n = (x + dx, y + dy)
                if n in coords:
                    neighbors.append(n)
        adj[(x, y)] = neighbors
    # ノード: 端点(1)または分岐点(>2)
    nodes = {p for p, nbs in adj.items() if len(nbs) != 2}
    paths = []
    visited = set()
    # エンドポイントからのパス抽出
    endpoints = [p for p in nodes if len(adj[p]) == 1]
    for start in endpoints:
        if start in visited:
            continue
        path = [start]
        curr = start
        prev = None
        while True:
            visited.add(curr)
            nbs = [n for n in adj[curr] if n != prev]
            if not nbs:
                break
            nxt = nbs[0]
            path.append(nxt)
            prev, curr = curr, nxt
            if curr in nodes and curr != start:
                visited.add(curr)
                break
        paths.append(path)
    # 閉ループ（ループ状パス）を探索
    remaining = set(adj.keys()) - visited
    while remaining:
        start = remaining.pop()
        path = [start]
        curr = start
        prev = None
        while True:
            visited.add(curr)
            remaining.discard(curr)
            # 未訪問の隣接ノードのみを探索
            nbs = [n for n in adj[curr] if n != prev and n not in visited]
            if not nbs:
                break
            nxt = nbs[0]
            path.append(nxt)
            prev, curr = curr, nxt
            if curr == start:
                break
        if len(path) > 1:
            paths.append(path)
    return paths

def rdp(path: list[tuple[int,int]], eps: float) -> list[tuple[int,int]]:
    """
    Ramer-Douglas-Peucker アルゴリズムでパスを簡略化
    """
    if len(path) <= 2:
        return path
    start, end = path[0], path[-1]
    x1, y1 = start
    x2, y2 = end
    max_dist = 0.0
    index = 0
    # 端点以外の点の直線からの距離を計算
    for i in range(1, len(path) - 1):
        x0, y0 = path[i]
        num = abs((y2 - y1) * x0 - (x2 - x1) * y0 + x2 * y1 - y2 * x1)
        den = np.hypot(y2 - y1, x2 - x1)
        dist = num / den if den != 0 else np.hypot(x0 - x1, y0 - y1)
        if dist > max_dist:
            max_dist = dist
            index = i
    if max_dist > eps:
        left = rdp(path[: index + 1], eps)
        right = rdp(path[index:], eps)
        return left[:-1] + right
    else:
        return [start, end]

# パスを近接・方向でソート
def reorder_paths(paths: list[list[tuple[int,int]]], angle_weight: float = 1.0) -> list[list[tuple[int,int]]]:
    if not paths:
        return []
    remaining = paths[:]
    # 初期パス選択: 原点から最も近いパスを選択
    origin = (0, 0)
    best_idx = 0
    best_cost = float('inf')
    best_rev = False
    for idx, path in enumerate(remaining):
        start, end = path[0], path[-1]
        d0 = (start[0]-origin[0])**2 + (start[1]-origin[1])**2
        d1 = (end[0]-origin[0])**2 + (end[1]-origin[1])**2
        if d1 < d0:
            cost, rev = d1, True
        else:
            cost, rev = d0, False
        if cost < best_cost:
            best_cost, best_idx, best_rev = cost, idx, rev
    # 最適開始パスを取り出し、必要なら反転
    path = remaining.pop(best_idx)
    if best_rev:
        path = list(reversed(path))
    ordered = [path]
    while remaining:
        prev = ordered[-1]
        # 前パスの末尾進行方向（端末2点間ベクトル）
        if len(prev) >= 2:
            prev_dir = (prev[-1][0] - prev[-2][0], prev[-1][1] - prev[-2][1])
        else:
            prev_dir = (1, 0)
        prev_end = prev[-1]
        best_idx = 0
        best_rev = False
        best_cost = float('inf')
        for idx, path in enumerate(remaining):
            # パスを正順/逆順で検討
            for rev in (False, True):
                if not rev:
                    cand_start = path[0]
                    cand_dir = (path[1][0] - cand_start[0], path[1][1] - cand_start[1]) if len(path) >= 2 else (1, 0)
                else:
                    cand_start = path[-1]
                    cand_dir = (path[-2][0] - cand_start[0], path[-2][1] - cand_start[1]) if len(path) >= 2 else (1, 0)
                # 距離コスト
                dist = math.hypot(prev_end[0] - cand_start[0], prev_end[1] - cand_start[1])
                # 方向コスト（角度差）
                dot = prev_dir[0]*cand_dir[0] + prev_dir[1]*cand_dir[1]
                norm = math.hypot(prev_dir[0], prev_dir[1]) * math.hypot(cand_dir[0], cand_dir[1])
                angle = math.acos(max(-1, min(1, dot/norm))) if norm != 0 else 0
                cost = dist + angle_weight * angle
                if cost < best_cost:
                    best_cost = cost
                    best_idx = idx
                    best_rev = rev
        path = remaining.pop(best_idx)
        if best_rev:
            path = list(reversed(path))
        ordered.append(path)
    return ordered

def plan_commands_from_image(img_path: str, width: int = 600, height: int = 420, eps: float = 2.0, min_move: float = 2.0) -> list[tuple]:
    """
    画像からスケルトンを抽出し、RDP で簡略化したコマンド列を返します。
    """
    bin_img = preprocess_image(img_path, width, height)
    skeleton = skeletonize_image(bin_img)
    # パス抽出・ソート
    raw_paths = extract_skeleton_paths(skeleton)
    raw_paths = reorder_paths(raw_paths)
    commands = []
    for path in raw_paths:
        simp = rdp(path, eps)
        # 先頭に移動
        x0, y0 = simp[0]
        commands.append(('move', x0, y0))
        commands.append(('down',))
        last_x, last_y = x0, y0
        # ステップが小さいものはスキップ
        for x, y in simp[1:]:
            dist = ((x - last_x)**2 + (y - last_y)**2)**0.5
            if dist < min_move:
                continue
            commands.append(('move', x, y))
            last_x, last_y = x, y
        commands.append(('up',))
    return commands
