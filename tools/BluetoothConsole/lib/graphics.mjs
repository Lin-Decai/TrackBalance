import { formatValue } from "./telemetry.mjs";

const svgNamespace = "http://www.w3.org/2000/svg";
const isPair = (point) => Array.isArray(point) && point.length === 2 && point.every(Number.isFinite);
const coordinateText = (value) => value && Math.abs(value) < .001 ? value.toExponential(2) : formatValue(value);
const pointText = ([x, y]) => "(" + coordinateText(x) + ", " + coordinateText(y) + ")";

function graphicStyle(node, style = {}) {
  const { width, height, align, background, color, axisColor, gridColor, selectionColor, fit, filter } = style;
  for (const [property, value] of Object.entries({
    width, height, background, color, "axis-color": axisColor, "grid-color": gridColor,
    "selection-color": selectionColor, fit, filter,
  })) {
    if (value == null) continue;
    const length = (property === "width" || property === "height") && typeof value === "number";
    node.style.setProperty("--graphic-" + property, length ? value + "px" : value);
  }
  if (align) node.dataset.graphicAlign = align;
}

export function imageView(document, id, spec) {
  let src = spec.src;
  if (!src && spec.type === "svg" && typeof spec.markup === "string") {
    const template = document.createElement("template");
    template.innerHTML = spec.markup;
    const svg = template.content.firstElementChild;
    if (svg?.namespaceURI !== svgNamespace || svg.localName !== "svg") {
      throw new Error("SVG 模块 " + id + " 需要完整的 <svg> 元素。");
    }
    const markup = new document.defaultView.XMLSerializer().serializeToString(svg);
    src = "data:image/svg+xml;charset=utf-8," + encodeURIComponent(markup);
  }
  if (!src) throw new Error("图片模块 " + id + " 需要 src 或 SVG 内容。");

  const node = document.createElement("figure");
  node.className = "data-module image-module";
  graphicStyle(node, spec.style);
  if (spec.label) {
    const caption = document.createElement("figcaption");
    caption.textContent = spec.label;
    node.append(caption);
  }
  const display = document.createElement("div");
  display.className = "graphic-display image-display";
  node.append(display);
  const image = document.createElement("img");
  image.alt = spec.alt ?? spec.label ?? id;
  image.loading = "lazy";
  image.decoding = "async";
  if (spec.type === "svg" && spec.style?.color) {
    image.addEventListener("load", () => {
      if (!image.src.startsWith("data:") && !image.src.startsWith(document.location.origin + "/")) return;
      display.style.setProperty("--svg-mask", "url(" + JSON.stringify(image.src) + ")");
      display.classList.add("svg-tint");
    }, { once: true });
  }
  image.addEventListener("error", () => {
    const message = document.createElement("p");
    message.className = "help";
    message.textContent = "图片加载失败";
    image.replaceWith(message);
  }, { once: true });
  image.src = src;
  display.append(image);
  return { node };
}

function axisRange(axis, values) {
  if (axis.min !== undefined) return [axis.min, axis.max];
  if (!values.length) return [0, 1];
  let min = values[0];
  let max = min;
  for (const value of values) {
    min = Math.min(min, value);
    max = Math.max(max, value);
  }
  const padding = min === max ? Math.max(1, Math.abs(min) * .05) : (max - min) * .06;
  return [min - padding, max + padding];
}

function nearestOnLine(points, screen, cursor) {
  let hit = points[0];
  let nearest = Infinity;
  for (let index = 1; index < screen.length; index++) {
    const [ax, ay] = screen[index - 1];
    const [bx, by] = screen[index];
    const dx = bx - ax;
    const dy = by - ay;
    const lengthSquared = dx * dx + dy * dy;
    const projection = ((cursor.x - ax) * dx + (cursor.y - ay) * dy) / (lengthSquared || 1);
    const fraction = Math.max(0, Math.min(1, projection));
    const distance = Math.hypot(cursor.x - ax - fraction * dx, cursor.y - ay - fraction * dy);
    if (distance >= nearest) continue;
    nearest = distance;
    const [startX, startY] = points[index - 1];
    const [endX, endY] = points[index];
    hit = [startX + (endX - startX) * fraction, startY + (endY - startY) * fraction];
  }
  return hit;
}

export function xyView(document, id, spec, request, canRun) {
  const { label = id, x = {}, y = {}, points = [], lines = [], equalScale = false } = spec;
  for (const { min, max } of [x, y]) {
    if ((min !== undefined || max !== undefined) &&
        (![min, max, max - min].every(Number.isFinite) || max <= min)) {
      throw new Error("坐标图 " + id + " 的轴范围无效。");
    }
  }
  const element = (tag, attributes = {}) => {
    const node = document.createElementNS(svgNamespace, tag);
    for (const [name, value] of Object.entries(attributes)) node.setAttribute(name, value);
    return node;
  };
  const node = document.createElement("article");
  node.className = "data-module xy-module";
  graphicStyle(node, spec.style);
  const heading = document.createElement("h3");
  heading.textContent = label;
  const svg = element("svg", { class: "graphic-display xy-plot", role: "group", "aria-label": label });
  const grid = element("g", { class: "xy-grid", "aria-hidden": "true" });
  const layer = element("svg", { overflow: "hidden" });
  svg.append(grid, layer);
  const output = document.createElement("output");
  output.textContent = spec.hint ?? "点选坐标点或线段";
  node.append(heading, svg, output);

  let selected;
  let lastLayout;
  const targets = [
    ...lines.map((line, index) => target(line, "line", index)),
    ...points.map((point, index) => target(point, "point", index)),
  ];

  function target(spec, kind, index) {
    const isPoint = kind === "point";
    const name = spec.label ?? (isPoint ? "点 " : "线 ") + (index + 1);
    if (!isPoint && (!Array.isArray(spec.points) || spec.points.length < 2 || !spec.points.every(isPair))) {
      throw new Error("坐标图 " + id + " 中的" + name + "需要至少两个坐标。");
    }
    const node = element("g", { class: "xy-target xy-" + kind, role: "button", "aria-label": name, "aria-pressed": "false" });
    const title = element("title");
    title.textContent = name;
    const tag = isPoint ? "circle" : "polyline";
    const mark = element(tag, { class: "xy-mark" });
    const hit = element(tag, { class: "xy-hit" });
    if (isPoint) {
      const radius = Number.isFinite(spec.radius) && spec.radius > 0 ? spec.radius : 5;
      mark.setAttribute("r", radius);
      hit.setAttribute("r", Math.max(12, radius + 5));
    }
    if (Number.isFinite(spec.strokeWidth) && spec.strokeWidth > 0) {
      node.style.setProperty("--xy-stroke", spec.strokeWidth + "px");
    }
    if (Number.isFinite(spec.hitWidth) && spec.hitWidth > 0) {
      node.style.setProperty("--xy-hit", spec.hitWidth + "px");
    }
    node.append(title, mark, hit);
    const caption = isPoint && spec.label ? element("text", { class: "xy-point-label" }) : null;
    if (caption) {
      caption.textContent = spec.label;
      node.append(caption);
    }
    if (spec.color) node.style.setProperty("--xy-color", spec.color);
    if (spec.muted) node.classList.add("xy-muted");
    if (spec.background) node.classList.add("xy-background");
    /* static 的线只用来显示（例如平滑后的中心线），不参与点选。
     * 注意必须连子元素一起禁用：CSS 里 .xy-hit 显式设了 pointer-events: stroke，
     * 子元素的显式值会覆盖父级的 none，否则这条线仍然会吞掉点击。 */
    if (spec.static) {
      node.style.pointerEvents = "none";
      mark.style.pointerEvents = "none";
      hit.style.pointerEvents = "none";
      node.setAttribute("aria-disabled", "true");
    }
    layer.append(node);
    const action = typeof spec.run === "function" ? { label: name, run: spec.run, enabledWhen: spec.enabledWhen } : null;
    const item = { id: spec.id ?? kind + "-" + (index + 1), name, kind, spec, node, mark, hit, caption, action };
    node.addEventListener("click", (event) => select(item, event));
    node.addEventListener("keydown", (event) => {
      if ((event.key !== "Enter" && event.key !== " ") || event.repeat) return;
      event.preventDefault();
      select(item);
    });
    return item;
  }

  function select(item, event) {
    if (item.node.hasAttribute("hidden") || !item.points?.length) return;
    let hit = item.points[0];
    if (item.kind === "line" && event?.detail) {
      const matrix = svg.getScreenCTM();
      if (matrix) {
        const cursor = svg.createSVGPoint();
        cursor.x = event.clientX;
        cursor.y = event.clientY;
        hit = nearestOnLine(item.points, item.screen, cursor.matrixTransform(matrix.inverse()));
      }
    }
    const [x, y] = hit;
    const selection = { id: item.id, kind: item.kind, label: item.name, x, y };
    if (item.kind === "line") selection.points = item.points.map((point) => [...point]);
    if (item.action && !request(item.action, selection)) return;
    selected?.node.setAttribute("aria-pressed", "false");
    selected = item;
    item.node.setAttribute("aria-pressed", "true");
    showCoordinates(item, hit);
  }

  /* 沿线方向箭头：每 70px 画一个，方向由 spec.arrowDir() 决定（顺时针/逆时针切换）。
   * 用来提示"车会朝哪个方向跑"，比单纯看线更直观。 */
  function drawArrows(item, screen) {
    if (!item.arrowLayer) {
      item.arrowLayer = element("g", { class: "xy-arrows", "aria-hidden": "true" });
      item.node.append(item.arrowLayer);
    }
    const layerArrows = item.arrowLayer;
    layerArrows.replaceChildren();
    const direction = typeof item.spec.arrowDir === "function"
      ? (item.spec.arrowDir() >= 0 ? 1 : -1) : 1;
    const step = 70;
    let travelled = 0;
    let next = 34;
    for (let i = 1; i < screen.length; i++) {
      const [x0, y0] = screen[i - 1];
      const [x1, y1] = screen[i];
      const length = Math.hypot(x1 - x0, y1 - y0);
      if (length < 1e-6) continue;
      while (next <= travelled + length) {
        const t = (next - travelled) / length;
        const px = x0 + (x1 - x0) * t;
        const py = y0 + (y1 - y0) * t;
        let ux = (x1 - x0) / length * direction;
        let uy = (y1 - y0) / length * direction;
        const size = 5.2;
        const tip = [px + ux * size, py + uy * size];
        const back = [px - ux * size * 0.55, py - uy * size * 0.55];
        const side = [-uy * size * 0.62, ux * size * 0.62];
        layerArrows.append(element("path", {
          d: "M" + tip.join(",") + "L" + [back[0] + side[0], back[1] + side[1]].join(",") +
             "L" + [back[0] - side[0], back[1] - side[1]].join(",") + "Z",
        }));
        next += step;
      }
      travelled += length;
    }
  }

  function showCoordinates(item, position) {
    const text = item.name + "  " + pointText(position);
    if (output.textContent !== text) output.textContent = text;
  }

  function drawGrid(area, xRange, yRange) {
    const { left, top, width, height } = area;
    const right = left + width;
    const bottom = top + height;
    grid.replaceChildren(element("rect", { x: left, y: top, width, height }));
    const tickAxis = (range, divisions, horizontal) => {
      const span = range[1] - range[0];
      const ideal = span / divisions;
      const base = 10 ** Math.floor(Math.log10(ideal));
      const step = [1, 2, 2.5, 5, 10].find((scale) => scale * base >= ideal) * base;
      const first = Math.ceil(range[0] / step);
      const count = Math.floor(range[1] / step) - first + 1;
      for (let index = 0; index < Math.min(count, divisions + 1); index++) {
        const tick = (first + index) * step;
        const fraction = (tick - range[0]) / span;
        const position = horizontal ? left + fraction * width : bottom - fraction * height;
        const attrs = horizontal ? { x1: position, x2: position, y1: top, y2: bottom } :
          { x1: left, x2: right, y1: position, y2: position };
        const text = horizontal ? { x: position, y: bottom + 15, "text-anchor": "middle" } :
          { x: left - 7, y: position, "text-anchor": "end", "dominant-baseline": "middle" };
        const value = element("text", text);
        value.textContent = coordinateText(tick);
        grid.append(element("line", attrs), value);
      }
    };
    tickAxis(xRange, Math.max(1, Math.min(6, Math.floor(width / 52))), true);
    tickAxis(yRange, Math.max(1, Math.min(5, Math.floor(height / 43))), false);
    const xTitle = element("text", { x: left + width / 2, y: bottom + 32, "text-anchor": "middle" });
    const yTitle = element("text", {
      transform: "translate(" + Math.max(10, left - 47) + " " + (top + height / 2) + ") rotate(-90)",
      "text-anchor": "middle",
    });
    xTitle.textContent = x.label ?? "X";
    yTitle.textContent = y.label ?? "Y";
    grid.append(xTitle, yTitle);
  }

  function update(read) {
    const width = svg.clientWidth;
    const height = svg.clientHeight;
    if (width < 100 || height < 70) return;
    const readCoordinate = (value) => typeof value === "number" ? value : read(value);
    const coordinates = targets.flatMap((item) => {
      const source = item.spec;
      const data = item.kind === "point" ? [[readCoordinate(source.x), readCoordinate(source.y)]] : source.points;
      item.points = data.every(isPair) ? data : [];
      return item.points;
    });
    const xRange = axisRange(x, coordinates.map(([value]) => value));
    const yRange = axisRange(y, coordinates.map(([, value]) => value));
    const dx = xRange[1] - xRange[0];
    const dy = yRange[1] - yRange[0];
    const area = { left: 57, top: 13, width: width - 73, height: height - 52 };
    if (equalScale) {
      const scale = Math.min(area.width / dx, area.height / dy);
      area.left += (area.width - dx * scale) / 2;
      area.top += (area.height - dy * scale) / 2;
      area.width = dx * scale;
      area.height = dy * scale;
    }
    const layout = [width, height, ...xRange, ...yRange].join(",");
    if (layout !== lastLayout) {
      lastLayout = layout;
      svg.setAttribute("viewBox", "0 0 " + width + " " + height);
      for (const [key, value] of Object.entries({ x: area.left, y: area.top, width: area.width, height: area.height })) {
        layer.setAttribute(key, value);
      }
      layer.setAttribute("viewBox", [area.left, area.top, area.width, area.height].join(" "));
      drawGrid(area, xRange, yRange);
    }
    for (const item of targets) {
      const screen = item.points.map(([x, y]) => [
        area.left + (x - xRange[0]) / dx * area.width,
        area.top + (yRange[1] - y) / dy * area.height,
      ]);
      item.screen = screen;
      const point = item.kind === "point";
      const outside = point && screen.length && (
        screen[0][0] < area.left || screen[0][0] > area.left + area.width ||
        screen[0][1] < area.top || screen[0][1] > area.top + area.height);
      /* 点跑出坐标范围时不要整个隐藏 —— 那样完全看不到"系统认为车在哪"。
       * 改成贴到边界上并标记 data-clamped，用样式区分（虚线红圈）。 */
      if (!screen.length) {
        item.node.setAttribute("hidden", "");
        continue;
      }
      item.node.removeAttribute("hidden");
      let clamped = false;
      if (point) {
        const [sx, sy] = screen[0];
        const cx = Math.min(area.left + area.width, Math.max(area.left, sx));
        const cy = Math.min(area.top + area.height, Math.max(area.top, sy));
        clamped = (cx !== sx) || (cy !== sy);
        screen[0] = [cx, cy];
      }
      item.node.setAttribute("data-clamped", String(clamped));
      const enabled = !item.action || canRun(item.action);
      item.node.setAttribute("aria-disabled", String(!enabled));
      item.node.setAttribute("tabindex", enabled ? "0" : "-1");
      if (point) {
        const [x, y] = screen[0];
        item.node.setAttribute("transform", "translate(" + x + " " + y + ")");
        if (item.caption) {
          const offset = item.mark.r.baseVal.value + 5;
          const left = x > area.left + area.width - 50 - offset;
          item.caption.setAttribute("x", left ? -offset : offset);
          item.caption.setAttribute("y", 4);
          item.caption.setAttribute("text-anchor", left ? "end" : "start");
        }
      } else {
        const path = screen.map((pair) => pair.join(",")).join(" ");
        item.mark.setAttribute("points", path);
        item.hit.setAttribute("points", path);
        if (item.spec.arrows) drawArrows(item, screen);
      }
    }
    if (selected?.kind === "point" && !selected.node.hasAttribute("hidden")) {
      showCoordinates(selected, selected.points[0]);
    }
  }

  return { node, svg, update };
}
