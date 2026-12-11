#!/usr/bin/env python3
"""
图片颜色拾取器
  布局：
    顶部  —— 粘贴图片路径输入区（一次可粘多个路径，空格/换行/分号分隔；目录会展开）
    左侧  —— 缩略图列表（竖排，可滚动，点选切换）
    右侧  —— 大图区，左键点击任意位置读取 RGB/HSV/Hex/灰度
    底部  —— 最近一次取色结果：色块 + 数值
"""

import os
import numpy as np
import cv2

from tkinter import (Tk, Frame, Canvas, Label, Scrollbar, Text,
                     W, Y, NW, BOTH, X)

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


# ----------------------------------------------------------------------------
#  工具：像素值
# ----------------------------------------------------------------------------
def pixel_info(img_bgr, x, y):
    """取 (x, y) 的 BGR → RGB / HSV / Hex / 灰度"""
    b, g, r = (int(c) for c in img_bgr[y, x])
    hsv = cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0, 0]
    h, s, v = int(hsv[0]), int(hsv[1]), int(hsv[2])
    gray = int(round(0.114 * b + 0.587 * g + 0.299 * r))
    return {
        "pos": (x, y),
        "bgr": (b, g, r),
        "rgb": (r, g, b),
        "hsv": (h, s, v),
        "gray": gray,
        "hex": f"#{r:02x}{g:02x}{b:02x}",
    }


def split_paths(payload):
    """把粘贴内容切成路径列表：兼容换行 / 空格 / 分号；带引号的路径去引号"""
    import re
    payload = payload.replace("\n", " ").replace(";", " ")
    # 带空格的引号路径优先整体抽出
    quoted = re.findall(r'"([^"]+)"', payload)
    payload = re.sub(r'"[^"]+"', " ", payload)
    return quoted + [p.strip() for p in payload.split() if p.strip()]


# ----------------------------------------------------------------------------
#  主界面
# ----------------------------------------------------------------------------
class ColorPickerApp:
    THUMB_W = 160          # 缩略图宽
    THUMB_H = 120          # 缩略图高

    def __init__(self, master):
        self.master = master
        master.title("Image Color Picker")
        master.geometry("1280x800")
        master.minsize(900, 600)

        self.images = []                    # [(path, cv BGR Mat), ...]
        self.current_idx = -1
        self.crosshair_pos = None           # 当前取色点（原图坐标）

        self._build_ui()

        # 默认焦点在路径输入框，打开即可 Ctrl+V
        self.path_box.focus_set()

        # 初始图片（命令行参数）
        import sys
        if len(sys.argv) > 1:
            self.add_paths([a for a in sys.argv[1:]])

    # ------------------------------------------------------------------
    def _build_ui(self):
        # ---- 顶部：粘贴路径 ----
        top = Frame(self.master, bg="#1e1e1e")
        top.pack(side="top", fill=X, padx=6, pady=4)

        Label(top, text="路径:", bg="#1e1e1e", fg="#cccccc",
              font=("Microsoft YaHei UI", 10)).pack(side="left", padx=(6, 2))

        self.path_box = Text(top, width=110, height=1, bg="#2b2b2b", fg="#e0e0e0",
                             insertbackground="#e0e0e0",
                             font=("Consolas", 10), relief="flat")
        self.path_box.pack(side="left", fill=X, expand=True, padx=4, pady=2)
        self.path_box.bind("<Return>", lambda e: self._load_from_box())

        # Ctrl+V 全局绑定（焦点在列表/大图上也有效）
        self.master.bind("<Control-v>", self._on_ctrl_v)
        self.master.bind("<Control-V>", self._on_ctrl_v)
        self.path_box.bind("<Control-v>", self._on_ctrl_v)
        self.path_box.bind("<Control-V>", self._on_ctrl_v)

        from tkinter import Button
        def _add_btn():
            self._load_from_box()
            self.path_box.focus_set()
        def _clear_btn():
            self._clear_all()
            self.path_box.focus_set()
        Button(top, text="加  入", bg="#3b6ea5", fg="white",
               font=("Microsoft YaHei UI", 10), relief="flat", takefocus=0,
               activebackground="#4d84c0", command=_add_btn
               ).pack(side="left", padx=4, pady=2, ipady=2)
        Button(top, text="清  空", bg="#4a4a4a", fg="#e0e0e0",
               font=("Microsoft YaHei UI", 10), relief="flat", takefocus=0,
               activebackground="#5a5a5a", command=_clear_btn
               ).pack(side="left", padx=2, pady=2, ipady=2)
        # 粘贴按钮
        def _paste_btn():
            self._on_ctrl_v(None)
        Button(top, text="📋 粘贴", bg="#2e7d32", fg="white",
               font=("Microsoft YaHei UI", 10), relief="flat", takefocus=0,
               activebackground="#388e3c", command=_paste_btn
               ).pack(side="left", padx=4, pady=2, ipady=2)
        self.clip_status = Label(top, bg="#1e1e1e", fg="#777777",
              font=("Microsoft YaHei UI", 8))
        self.clip_status.pack(side="left", padx=4)
        Label(top, text="(支持一次粘贴多个路径 空格/换行分隔, 目录自动展开)",
              bg="#1e1e1e", fg="#777777",
              font=("Microsoft YaHei UI", 8)).pack(side="left", padx=6)

        # ---- 左侧：缩略图列表 ----
        left = Frame(self.master, width=200, bg="#2b2b2b")
        left.pack(side="left", fill=Y, padx=(6, 3), pady=4)
        left.pack_propagate(False)

        Label(left, text="图片列表", bg="#2b2b2b", fg="#cccccc",
              font=("Microsoft YaHei UI", 9)).pack(anchor="w", padx=8, pady=(8, 4))

        thumb_wrap = Frame(left)
        thumb_wrap.pack(fill=BOTH, expand=True, padx=4)

        thumb_canvas = Canvas(thumb_wrap, width=self.THUMB_W + 8,
                              bg="#2b2b2b", highlightthickness=0)
        thumb_scroll = Scrollbar(thumb_wrap, orient="vertical")

        thumb_canvas.configure(yscrollcommand=thumb_scroll.set)
        thumb_scroll.configure(command=thumb_canvas.yview)

        thumb_scroll.pack(side="right", fill=Y)
        thumb_canvas.pack(side="left", fill=BOTH, expand=True)

        self.thumb_canvas = thumb_canvas
        self._thumb_photos = []
        self._sel_items = []       # 每缩略图对应的 sel 矩形 item id（按 idx 顺序）
        self._build_thumbnails()

        # ---- 底部：颜色提取展示（先 pack，确保 expand 的主图不会吃掉它的空间）----
        bottom = Frame(self.master, bg="#2b2b2b")
        bottom.pack(side="bottom", fill=X, padx=6, pady=(2, 6))
        bottom.pack_propagate(False)
        bottom.configure(height=96)

        self.swatch = Label(bottom, bg="#1e1e1e", width=16)
        self.swatch.grid(row=0, column=0, rowspan=2, padx=(10, 6), pady=8,
                         sticky="nsew")
        self.info_label = Label(bottom, bg="#2b2b2b", fg="#e0e0e0", anchor="center",
                                justify="left", font=("Consolas", 12))
        self.info_label.grid(row=0, column=1, rowspan=2, padx=8, sticky="nsew")
        bottom.columnconfigure(1, weight=1)
        bottom.columnconfigure(0, weight=0)
        self.info_label.configure(
            text=("尚未取色\n"
                  "顶栏粘贴路径回车加载 → 左键单击取色 → 右键拖动平移 / 滚轮缩放"))

        # ---- 主图区（最后 pack + expand，占据剩余空间，不会覆盖底部）----
        right = Frame(self.master, bg="#3c3c3c")
        right.pack(side="left", fill=BOTH, expand=True, padx=3, pady=2)

        self.big_canvas = Canvas(right, bg="#3c3c3c", highlightthickness=0)
        self.big_canvas.pack(fill=BOTH, expand=True, padx=4, pady=(4, 2))
        # 左键：单击取色；双击：复原填满；右键：拖动平移；滚轮：放大缩小
        self.big_canvas.bind("<ButtonRelease-1>", self._on_big_pick)
        self.big_canvas.bind("<Double-Button-1>", lambda e: self._fit_page())
        self.big_canvas.bind("<Button-3>", self._on_pan_press)
        self.big_canvas.bind("<B3-Motion>", self._on_pan_move)
        self.big_canvas.bind("<ButtonRelease-3>", self._on_pan_release)
        self.big_canvas.bind("<Configure>", lambda e: self._on_canvas_resized())
        # 滚轮（Linux X11 = Button-4/5；Windows/mac = MouseWheel）
        self.big_canvas.bind("<Button-4>", lambda e: self._zoom(e, 1.20))
        self.big_canvas.bind("<Button-5>", lambda e: self._zoom(e, 1 / 1.20))
        self.big_canvas.bind("<MouseWheel>",
                             lambda e: self._zoom(e, 1.15 if e.delta > 0 else 1 / 1.15))

        self.big_pil = None
        self.big_cv = None
        self.view_scale = None          # 当前放大倍数（显示像素/原图像素）
        self.ox = 0.0                   # 原图(0,0) 在画布上的 x 偏移
        self.oy = 0.0
        self._render_scale = None       # 已生成小图的倍率，避免重复缩放
        self._big_img_item = None
        self._pan = None                # 右键平移起点 (x, y, ox0, oy0)
        self._big_photo = None
        self._cross_ids = []
        self.MIN_SCALE = 0.02
        self.MAX_SCALE = 32.0

    # ------------------------------------------------------------------
    #  顶部路径加载
    # ------------------------------------------------------------------
    def _load_from_box(self):
        """输入框已非空：清掉内容并加载"""
        text = self.path_box.get("1.0", "end")
        self.path_box.delete("1.0", "end")
        if text.strip():
            self.add_paths(split_paths(text))
        return "break"

    def _read_clipboard(self):
        """读系统剪贴板文本，两条路：tkinter selection_get → xclip；失败时打印诊断"""
        # 1) tkinter
        try:
            clip = self.master.selection_get(selection="CLIPBOARD")
            if clip and clip.strip():
                return clip
            print("[clip] tkinter 返回空:", repr(clip))
        except Exception as e:
            print("[clip] tkinter 异常:", type(e).__name__, e)
        # 2) xclip
        import subprocess, shutil, sys
        xc = shutil.which("xclip")
        print(f"[clip] DISPLAY={os.environ.get('DISPLAY')!r} xclip={xc}")
        if xc:
            try:
                r = subprocess.run([xc, "-selection", "clipboard", "-o"],
                                   capture_output=True, text=True, timeout=5)
                print(f"[clip] xclip rc={r.returncode} stdout={r.stdout!r} stderr={r.stderr!r}")
                if r.stdout.strip():
                    return r.stdout
            except Exception as e:
                print("[clip] xclip 执行异常:", type(e).__name__, e)
        return ""

    def _on_ctrl_v(self, event):
        """Ctrl+V：剪贴板路径 → 输入框为空则直接加载，否则追加到框中"""
        clip = self._read_clipboard().strip()
        if not clip:
            print("剪贴板为空或无法读取")
            try:
                self.clip_status.configure(
                    text="剪贴板为空：先在别处复制（Ctrl+Shift+C / 右键 Copy），再点 📋粘贴 或按 Ctrl+V",
                    fg="#ffb74d")
            except Exception:
                pass
            return "break"
        try:
            self.clip_status.configure(text=f"已读入剪贴板: {len(clip)} 字符", fg="#81c784")
        except Exception:
            pass
        existing = self.path_box.get("1.0", "end").strip()
        if existing:
            self.path_box.insert("end", "\n" + clip)
            return "break"
        # 框是空的 → 直接加载
        self.add_paths(split_paths(clip))
        return "break"

    def add_paths(self, paths):
        added = 0
        skipped = []
        for p in paths:
            if os.path.isdir(p):
                for fn in sorted(os.listdir(p)):
                    fp = os.path.join(p, fn)
                    if os.path.splitext(fn)[1].lower() in IMG_EXTS:
                        if self._add_image(fp):
                            added += 1
                        else:
                            skipped.append(fp)
            elif os.path.isfile(p):
                if self._add_image(p):
                    added += 1
                else:
                    skipped.append(p)
            else:
                skipped.append(p)
        if skipped:
            print(f"跳过 {len(skipped)} 条路径:")
            for p in skipped[:10]:
                print(f"  - {p}")
            if len(skipped) > 10:
                print(f"  ... 共 {len(skipped)} 条")
        if added:
            try:
                self.clip_status.configure(text=f"已加载 {added} 张, 跳过 {len(skipped)} 条",
                                           fg="#81c784")
            except Exception:
                pass
            print(f"已加载 {added} 张图片, 共 {len(self.images)} 张")

    def _clear_all(self):
        self.images.clear()
        self.current_idx = -1
        self.big_cv = None
        self.big_pil = None
        self._render_scale = None
        self.view_scale = None
        self._build_thumbnails()
        self.big_canvas.delete("all")
        self.swatch.configure(bg="#1e1e1e")
        self.info_label.configure(text="列表已清空")

    # ------------------------------------------------------------------
    #  左侧缩略图
    # ------------------------------------------------------------------
    def _add_image(self, path):
        path = os.path.normpath(path).replace("\\", "/")
        if any(p == path for p, _ in self.images):
            return False
        img = cv2.imread(path, cv2.IMREAD_COLOR)
        if img is None:
            # 尝试补常见扩展名（用户可能忘贴后缀）
            for ext in (".jpg", ".jpeg", ".png", ".bmp"):
                img = cv2.imread(path + ext, cv2.IMREAD_COLOR)
                if img is not None:
                    path = path + ext
                    break
        if img is None:
            # OpenCV 可能不支持 .webp / .tiff → PIL 兜底
            try:
                from PIL import Image
                pil = Image.open(path).convert("RGB")
                img = cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)
            except Exception as e:
                print(f"读取失败: {path}  ({type(e).__name__}: {e})")
                return False
        self.images.append((path, img))
        self._build_thumbnails()
        self._select(len(self.images) - 1)
        return True

    def _make_thumbnail(self, img_BGR, target_w, target_h):
        from PIL import Image
        pil = Image.fromarray(cv2.cvtColor(img_BGR, cv2.COLOR_BGR2RGB))
        pil.thumbnail((target_w, target_h), Image.BILINEAR)
        return pil

    def _build_thumbnails(self):
        from PIL import ImageTk
        self.thumb_canvas.delete("all")
        self._thumb_photos = []
        self._sel_items = []

        for idx, (path, img) in enumerate(self.images):
            y = idx * (self.THUMB_H + 12)
            photo = ImageTk.PhotoImage(self._make_thumbnail(img, self.THUMB_W, self.THUMB_H))
            self._thumb_photos.append(photo)

            self.thumb_canvas.create_image(8, y + 4, image=photo, anchor="nw",
                                           tags=(f"thumb_{idx}",))
            name = os.path.basename(path)
            if len(name) > 22:
                name = name[:20] + "…"
            self.thumb_canvas.create_text(
                8, y + self.THUMB_H + 2, text=name, anchor="w",
                fill="#999999", tags=(f"thumb_{idx}",))
            # 选中高亮框（同一个 tag，点击框也能选；用 item id 单独改颜色）
            sel_id = self.thumb_canvas.create_rectangle(
                4, y, 4 + self.THUMB_W + 8, y + self.THUMB_H + 14,
                fill="", outline="#2b2b2b", tags=(f"thumb_{idx}",))
            self._sel_items.append(sel_id)

            self.thumb_canvas.tag_bind(f"thumb_{idx}", "<Button-1>",
                                       lambda e, i=idx: self._select(i))

        self.thumb_canvas.configure(scrollregion=(0, 0, self.THUMB_W + 20,
                                                  max(0, len(self.images)) * (self.THUMB_H + 12)))

    def _select(self, idx):
        if idx < 0 or idx >= len(self.images):
            return
        self.current_idx = idx
        self.crosshair_pos = None

        for i, sel_id in enumerate(self._sel_items):
            outline = "#4da6ff" if i == idx else "#2b2b2b"
            self.thumb_canvas.itemconfigure(sel_id, outline=outline)

        self._load_big(idx)
        self._reset_bottom()

    def _reset_bottom(self):
        self.swatch.configure(bg="#1e1e1e")
        self.info_label.configure(
            text=os.path.basename(self.images[self.current_idx][0])
                 + "  ——  左键点击任意位置取色")

    # ------------------------------------------------------------------
    #  右侧大图（填满 + 滚轮缩放 + 左键拖动平移）
    # ------------------------------------------------------------------
    def _load_big(self, idx):
        from PIL import Image
        img = self.images[idx][1]
        self.big_cv = img
        self.big_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        self._render_scale = None
        self.view_scale = None
        self.ox = self.oy = 0.0
        self.crosshair_pos = None
        self.big_canvas.update_idletasks()
        self._fit_page(init=True)

    def _canvas_size(self):
        cw = self.big_canvas.winfo_width()
        ch = self.big_canvas.winfo_height()
        return cw, ch

    def _fit_scale(self):
        """填满整个画布（保持比例，取能放下的最大倍数）"""
        cw, ch = self._canvas_size()
        if cw < 10 or ch < 10 or self.big_cv is None:
            return 1.0
        ih, iw = self.big_cv.shape[:2]
        return min(cw / iw, ch / ih)

    def _valid_max_scale(self):
        """最大放大倍数：以 10240 像素边为硬上限，防超大位图卡死内存"""
        if self.big_cv is None:
            return self.MAX_SCALE
        return min(self.MAX_SCALE, 10240.0 / max(1, self.big_cv.shape[1]))

    def _fit_page(self, init=False):
        """缩放图片以填满画布并居中"""
        vmax = self._valid_max_scale()
        fit = self._fit_scale()
        target = max(min(fit, vmax), self.MIN_SCALE)
        cw, ch = self._canvas_size()
        ih, iw = self.big_cv.shape[:2]
        dw, dh = iw * target, ih * target
        self.ox = (cw - dw) / 2.0
        self.oy = (ch - dh) / 2.0
        self.view_scale = target
        self._redraw_big()
        if init:
            self.big_canvas.update_idletasks()
            self._fit_page()

    def _on_canvas_resized(self):
        if self.view_scale is not None and self.big_cv is not None:
            self._redraw_big()

    def _zoom(self, event, factor):
        if self.big_cv is None or self.view_scale is None:
            return
        vmax = self._valid_max_scale()
        ns = max(min(self.view_scale * factor, vmax), self.MIN_SCALE)
        if ns == self.view_scale:
            return
        mx, my = event.x, event.y
        ax = (mx - self.ox) / self.view_scale
        ay = (my - self.oy) / self.view_scale
        self.ox = mx - ax * ns
        self.oy = my - ay * ns
        self.view_scale = ns
        self._redraw_big()

    def _redraw_big(self):
        if self.view_scale is None or self.big_cv is None or self.big_pil is None:
            return
        cw, ch = self._canvas_size()
        if cw < 10 or ch < 10:
            return

        # 位图尺寸 = 原图 * view_scale（1:1 坐标映射，保证取色精度）
        vw = max(1, int(self.big_cv.shape[1] * self.view_scale))
        vh = max(1, int(self.big_cv.shape[0] * self.view_scale))
        # 缩放变化不超过 5% 才复用上次生成的位图
        if self._render_scale is None or abs(self._render_scale - self.view_scale) / self.view_scale > 0.05:
            from PIL import Image, ImageTk
            self._render_scale = self.view_scale
            self._big_photo = ImageTk.PhotoImage(
                self.big_pil.resize((vw, vh), Image.BILINEAR))

        self.big_canvas.delete("all")
        self._big_img_item = self.big_canvas.create_image(
            self.ox, self.oy, image=self._big_photo, anchor="nw")
        self._update_crosshair()

    def _update_crosshair(self):
        for iid in self._cross_ids:
            try:
                self.big_canvas.delete(iid)
            except Exception:
                pass
        self._cross_ids = []
        if self.crosshair_pos is None or self.view_scale is None:
            return
        sx, sy = self.crosshair_pos
        if sx > self.big_cv.shape[1] - 1 or sy > self.big_cv.shape[0] - 1:
            return
        px, py = self.ox + sx * self.view_scale, self.oy + sy * self.view_scale
        L = 14
        for (x1, y1, x2, y2) in ((px - L, py, px + L, py), (px, py - L, px, py + L)):
            self._cross_ids.append(self.big_canvas.create_line(x1, y1, x2, y2,
                                                               fill="#ff5050", width=2))
        self._cross_ids.append(self.big_canvas.create_oval(px - 10, py - 10,
                                                           px + 10, py + 10,
                                                           outline="#ff5050", width=2))

    # ---- 左键单击：取色 ----
    def _on_big_pick(self, event):
        if self.big_cv is None or self.view_scale is None:
            return
        sx = (event.x - self.ox) / self.view_scale
        sy = (event.y - self.oy) / self.view_scale
        if sx < 0 or sy < 0 or sx > self.big_cv.shape[1] - 1 or sy > self.big_cv.shape[0] - 1:
            return
        sx = int(round(sx))
        sy = int(round(sy))
        self.crosshair_pos = (sx, sy)
        info = pixel_info(self.big_cv, sx, sy)
        self._update_bottom(info)
        self._update_crosshair()

    # ---- 右键拖动：平移 ----
    def _on_pan_press(self, event):
        if self.big_cv is None:
            return
        self._pan = (event.x, event.y, self.ox, self.oy)

    def _on_pan_move(self, event):
        if self._pan is None:
            return
        x0, y0, ox0, oy0 = self._pan
        dx, dy = event.x - x0, event.y - y0
        if abs(dx) > 2 or abs(dy) > 2:
            self.ox = ox0 + dx
            self.oy = oy0 + dy
            self._redraw_big()

    def _on_pan_release(self, event):
        self._pan = None

    # ---- 底部色框：BGR / HSV 分行显示 ----
    def _update_bottom(self, info):
        b, g, r_ch = info["bgr"]       # BGR 顺序
        h, s, v = info["hsv"]
        self.swatch.configure(bg=info["hex"])
        zoom = int(round(self.view_scale * 100)) if self.view_scale else 0
        self.info_label.configure(
            text=(f"位置 ({info['pos'][0]}, {info['pos'][1]})\n"
                  f"BGR : (  {b}, {g}, {r_ch} )\n"
                  f"HSV : ( {h}, {s}, {v} )    "
                  f"Hex : {info['hex'].upper()}    Gray : {info['gray']}    Zoom : {zoom}%"))


def main():
    master = Tk()
    ColorPickerApp(master)
    master.mainloop()


if __name__ == "__main__":
    main()
