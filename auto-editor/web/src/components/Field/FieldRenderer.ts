/**
 * 场地渲染器 —— 从 `dashboard-client/src/components/views/FieldView/Field.js` **移植**。
 *
 * 移植原则：**数学一行不改**，只做三件事：
 * 1. 剥掉 `lodash.cloneDeep`（本工程不引第三方依赖）→ 手写 `cloneOptions`；
 * 2. 剥掉 `CanvasRenderingContext2D.prototype` 扩展（污染全局）→ 改成模块内普通函数；
 * 3. 把 `switch (op.type)` 的 op 定义成 TS 可辨识联合 `FieldOp`，`default` 用 `never` 兜底。
 *
 * 变换链（与原实现逐行对应）：
 * - `render()`：`canvas.width = canvas.width`（清屏 + 变换复位）→ `scale(dpr, dpr)`
 *   → 算 `fieldSize = min(w,h) - 2*padding` → `renderField(居中矩形)`。
 * - `renderField()`：`save/translate/scale(w/fieldSize, h/fieldSize)/getTransform/restore`
 *   得到 **pageTransform**（像素坐标，`usePageFrame` 的 op 用它）；
 *   再 `translate(中心) / scale(w/fs, -h/fs) / rotate(π/2)` 得到 **fieldTransform**
 *   （英寸 → 屏幕；负号把 y 轴翻成向上；`rotate(π/2)` 是场地在世界里的朝向）。
 * - 每个 `translate/rotation/scale` op 之前先用 `setUserTransform()` 复位到 fieldTransform
 *   再叠加用户自己的变换。
 */

// ============================================================ op 类型（可辨识联合）

/** 坐标系缩放（影响后续所有 op） */
export interface OpScale {
  type: 'scale';
  scaleX: number;
  scaleY: number;
}

/** 坐标系旋转（弧度） */
export interface OpRotation {
  type: 'rotation';
  rotation: number;
}

/** 坐标系平移（英寸） */
export interface OpTranslate {
  type: 'translate';
  x: number;
  y: number;
}

/** 填充色（CSS 颜色） */
export interface OpFill {
  type: 'fill';
  color: string;
}

/** 描边色（CSS 颜色） */
export interface OpStroke {
  type: 'stroke';
  color: string;
}

/** 线宽（像素） */
export interface OpStrokeWidth {
  type: 'strokeWidth';
  width: number;
}

/** 圆 —— `stroke: true` 只描边，否则填充 */
export interface OpCircle {
  type: 'circle';
  x: number;
  y: number;
  radius: number;
  stroke?: boolean;
}

/** 多边形（自动闭合） */
export interface OpPolygon {
  type: 'polygon';
  xPoints: number[];
  yPoints: number[];
  stroke?: boolean;
}

/** 折线（不闭合，只描边） */
export interface OpPolyline {
  type: 'polyline';
  xPoints: number[];
  yPoints: number[];
}

/** 五次多项式参数曲线（原 `spline` op 的数学形式） */
export interface OpSpline {
  type: 'spline';
  ax: number;
  bx: number;
  cx: number;
  dx: number;
  ex: number;
  fx: number;
  ay: number;
  by: number;
  cy: number;
  dy: number;
  ey: number;
  fy: number;
}

/** 文本 */
export interface OpText {
  type: 'text';
  x: number;
  y: number;
  /** CSS font 简写，如 `"4px sans-serif"` */
  font: string;
  text: string;
  theta?: number;
  stroke?: boolean;
  /** true 用页面坐标系（像素），不跟随场地变换 */
  usePageFrame?: boolean;
}

/** 网格 */
export interface OpGrid {
  type: 'grid';
  x: number;
  y: number;
  theta: number;
  X: number;
  Y: number;
  pivotX: number;
  pivotY: number;
  width: number;
  height: number;
  numTicksX: number;
  numTicksY: number;
  usePageFrame?: boolean;
}

/** 全局透明度 */
export interface OpAlpha {
  type: 'alpha';
  alpha: number;
}

/** 位图（保留以兼容 dashboard 的 overlay 格式；本工程不加载图片） */
export interface OpImage {
  type: 'image';
  path: string;
  x: number;
  y: number;
  pivotX: number;
  pivotY: number;
  width: number;
  height: number;
  theta: number;
  usePageFrame?: boolean;
}

/** 所有画布 op */
export type FieldOp =
  | OpScale
  | OpRotation
  | OpTranslate
  | OpFill
  | OpStroke
  | OpStrokeWidth
  | OpCircle
  | OpPolygon
  | OpPolyline
  | OpSpline
  | OpText
  | OpGrid
  | OpAlpha
  | OpImage;

/** overlay = 一串 op */
export interface FieldOverlay {
  ops: FieldOp[];
}

// ============================================================ 配置

export interface FieldRendererOptions {
  /** 场地四周留白（像素） */
  padding: number;
  /** 场地边长（英寸），144 = 12×12 */
  fieldSize: number;
  /** 曲线细分数 */
  splineSamples: number;
  /** 网格线宽（像素） */
  gridLineWidth: number;
  /** 网格线色 */
  gridLineColor: string;
}

const DEFAULT_OPTIONS: FieldRendererOptions = {
  padding: 15,
  fieldSize: 12 * 12,
  splineSamples: 250,
  gridLineWidth: 1,
  gridLineColor: 'rgb(120, 120, 120)',
};

/** 浅拷贝（替代 `lodash.cloneDeep` —— 全是原始值） */
function cloneOptions(src: FieldRendererOptions): FieldRendererOptions {
  return {
    padding: src.padding,
    fieldSize: src.fieldSize,
    splineSamples: src.splineSamples,
    gridLineWidth: src.gridLineWidth,
    gridLineColor: src.gridLineColor,
  };
}

/**
 * 半像素对齐 —— 移植自 Field.js 同名函数。
 *
 * 不这样处理，1 像素宽的线会落在像素边界上，被抗锯齿抹成 2 像素的灰线。
 */
export function alignCoord(x: number, scaling: number): number {
  const roundX = Math.round(x * scaling);
  return (roundX + 0.5 * Math.sign(x - roundX)) / scaling;
}

/**
 * 取设备像素比。
 *
 * 浏览器里就是 `window.devicePixelRatio`；放到 Node（冒烟测试）下没有 `window`，
 * 退化成 1，保证渲染逻辑可以被无浏览器地跑通。
 */
function devicePixelRatioOf(): number {
  if (typeof window === 'undefined') return 1;
  return window.devicePixelRatio || 1;
}

/** 当前变换的缩放因子 —— 替代原型扩展 `getScalingFactors` */
function getScalingFactors(ctx: CanvasRenderingContext2D): { scalingX: number; scalingY: number } {
  const { a, b, c, d } = ctx.getTransform();
  return {
    scalingX: Math.sqrt(a * a + c * c),
    scalingY: Math.sqrt(b * b + d * d),
  };
}

/** 对齐后的 moveTo —— 替代原型扩展 `fineMoveTo` */
function fineMoveTo(ctx: CanvasRenderingContext2D, x: number, y: number): void {
  const { scalingX, scalingY } = getScalingFactors(ctx);
  ctx.moveTo(alignCoord(x, scalingX), alignCoord(y, scalingY));
}

/** 对齐后的 lineTo —— 替代原型扩展 `fineLineTo` */
function fineLineTo(ctx: CanvasRenderingContext2D, x: number, y: number): void {
  const { scalingX, scalingY } = getScalingFactors(ctx);
  ctx.lineTo(alignCoord(x, scalingX), alignCoord(y, scalingY));
}

// ============================================================ 图片缓存（兼容保留）

const imageCache = new Map<string, HTMLImageElement>();
const fieldsToRender = new Set<FieldRenderer>();

function loadImage(src: string): HTMLImageElement | null {
  const cached = imageCache.get(src);
  if (cached !== undefined) {
    return cached.complete ? cached : null;
  }
  const img = new Image();
  img.onload = () => {
    for (const field of fieldsToRender) field.render();
  };
  img.src = src;
  imageCache.set(src, img);
  return null;
}

// ============================================================ 渲染器

/**
 * 场地渲染器。
 *
 * 构造时拿 canvas 与 getContext('2d')；`setOverlay` 换内容；`render` 重画。
 * 画布尺寸由外层 `AutoFitCanvas` 负责（它会改 `canvas.width/height`），这里只管画。
 */
export class FieldRenderer {
  private readonly canvas: HTMLCanvasElement;
  private readonly ctx: CanvasRenderingContext2D;
  private readonly options: FieldRendererOptions;
  private overlay: FieldOverlay = { ops: [] };

  constructor(canvas: HTMLCanvasElement, options?: Partial<FieldRendererOptions>) {
    const ctx = canvas.getContext('2d');
    if (ctx === null) {
      throw new Error('FieldRenderer: 无法获取 2d 上下文');
    }
    this.canvas = canvas;
    this.ctx = ctx;
    this.options = cloneOptions(DEFAULT_OPTIONS);
    if (options !== undefined) {
      if (options.padding !== undefined) this.options.padding = options.padding;
      if (options.fieldSize !== undefined) this.options.fieldSize = options.fieldSize;
      if (options.splineSamples !== undefined) this.options.splineSamples = options.splineSamples;
      if (options.gridLineWidth !== undefined) this.options.gridLineWidth = options.gridLineWidth;
      if (options.gridLineColor !== undefined) this.options.gridLineColor = options.gridLineColor;
    }
  }

  /** 换 overlay（不自动重画，调用方接着调 `render`） */
  setOverlay(overlay: FieldOverlay): void {
    this.overlay = overlay;
  }

  /** 当前 overlay */
  getOverlay(): FieldOverlay {
    return this.overlay;
  }

  /** 重画 */
  render(): void {
    const { canvas, ctx } = this;

    // 赋同值 → 清空画布并把变换复位成单位矩阵（原实现如此）
    canvas.width = canvas.width;

    const dpr = devicePixelRatioOf();
    ctx.scale(dpr, dpr);

    const width = canvas.width / dpr;
    const height = canvas.height / dpr;
    const smallerDim = width < height ? width : height;
    const fieldSize = smallerDim - 2 * this.options.padding;

    fieldsToRender.add(this);

    this.renderField((width - fieldSize) / 2, (height - fieldSize) / 2, fieldSize, fieldSize);
  }

  /** 在 `(x, y, width, height)` 矩形里画整场 —— 变换链与原实现逐行一致 */
  private renderField(x: number, y: number, width: number, height: number): void {
    const { ctx, options: o } = this;

    // ---- pageTransform：像素坐标（含 dpr），供 usePageFrame 的 op 使用
    ctx.save();
    ctx.translate(x, y);
    ctx.scale(width / o.fieldSize, height / o.fieldSize);
    const pageTransform = ctx.getTransform();
    ctx.restore();

    // ---- fieldTransform：英寸 → 屏幕（y 向上）
    const originX = x + width / 2;
    const originY = y + height / 2;
    const rotation = Math.PI / 2;

    ctx.translate(originX, originY);
    ctx.scale(width / o.fieldSize, -height / o.fieldSize);
    ctx.rotate(rotation);

    const fieldTransform = ctx.getTransform();

    // ---- 用户变换状态
    let userOriginX = 0;
    let userOriginY = 0;
    let userRotation = 0;
    let userScaleX = 1;
    let userScaleY = 1;

    const setUserTransform = (): void => {
      ctx.setTransform(fieldTransform);
      ctx.translate(userOriginX, userOriginY);
      ctx.rotate(userRotation);
      ctx.scale(userScaleX, userScaleY);
    };

    ctx.lineCap = 'butt';

    for (const op of this.overlay.ops) {
      switch (op.type) {
        case 'scale':
          userScaleX = op.scaleX;
          userScaleY = op.scaleY;
          setUserTransform();
          break;

        case 'rotation':
          userRotation = op.rotation;
          setUserTransform();
          break;

        case 'translate':
          userOriginX = op.x;
          userOriginY = op.y;
          setUserTransform();
          break;

        case 'fill':
          ctx.fillStyle = op.color;
          break;

        case 'stroke':
          ctx.strokeStyle = op.color;
          break;

        case 'strokeWidth':
          ctx.lineWidth = op.width;
          break;

        case 'circle':
          ctx.beginPath();
          ctx.arc(op.x, op.y, op.radius, 0, 2 * Math.PI);
          if (op.stroke === true) ctx.stroke();
          else ctx.fill();
          break;

        case 'polygon': {
          const n = Math.min(op.xPoints.length, op.yPoints.length);
          if (n === 0) break;
          ctx.beginPath();
          fineMoveTo(ctx, op.xPoints[0] as number, op.yPoints[0] as number);
          for (let i = 1; i < n; i += 1) {
            fineLineTo(ctx, op.xPoints[i] as number, op.yPoints[i] as number);
          }
          ctx.closePath();
          if (op.stroke === true) ctx.stroke();
          else ctx.fill();
          break;
        }

        case 'polyline': {
          const n = Math.min(op.xPoints.length, op.yPoints.length);
          if (n === 0) break;
          ctx.beginPath();
          fineMoveTo(ctx, op.xPoints[0] as number, op.yPoints[0] as number);
          for (let i = 1; i < n; i += 1) {
            fineLineTo(ctx, op.xPoints[i] as number, op.yPoints[i] as number);
          }
          ctx.stroke();
          break;
        }

        case 'spline': {
          const { ax, bx, cx, dx, ex, fx, ay, by, cy, dy, ey, fy } = op;
          const samples = o.splineSamples;
          ctx.beginPath();
          fineMoveTo(ctx, fx, fy);
          for (let i = 0; i <= samples; i += 1) {
            const t = i / samples;
            const t2 = t * t;
            const t3 = t2 * t;
            const t4 = t3 * t;
            const sx = (ax * t + bx) * t4 + cx * t3 + dx * t2 + ex * t + fx;
            const sy = (ay * t + by) * t4 + cy * t3 + dy * t2 + ey * t + fy;
            ctx.lineTo(sx, sy);
          }
          ctx.stroke();
          break;
        }

        case 'image': {
          const image = loadImage(op.path);
          if (image === null) break;
          ctx.save();
          if (op.usePageFrame === true) ctx.setTransform(pageTransform);
          ctx.translate(op.x, op.y);
          if (op.usePageFrame !== true) ctx.scale(1, -1);
          ctx.rotate(op.theta);
          ctx.drawImage(image, -op.pivotX, -op.pivotY, op.width, op.height);
          ctx.restore();
          break;
        }

        case 'text':
          ctx.save();
          ctx.font = op.font;
          if (op.usePageFrame === true) ctx.setTransform(pageTransform);
          ctx.translate(op.x, op.y);
          if (op.usePageFrame !== true) ctx.scale(1, -1);
          ctx.rotate(op.theta ?? 0);
          if (op.stroke === true) ctx.strokeText(op.text, 0, 0);
          else ctx.fillText(op.text, 0, 0);
          ctx.restore();
          break;

        case 'grid': {
          ctx.save();
          if (op.usePageFrame === true) ctx.setTransform(pageTransform);
          ctx.translate(op.x, op.y);
          if (op.usePageFrame !== true) ctx.scale(1, -1);
          ctx.rotate(op.theta);
          ctx.translate(op.X, op.Y);

          ctx.strokeStyle = o.gridLineColor;

          const horSpacing = op.width / (op.numTicksX - 1);
          const vertSpacing = op.height / (op.numTicksY - 1);
          const dpr = devicePixelRatioOf();

          const factors = getScalingFactors(ctx);
          ctx.lineWidth = o.gridLineWidth / (factors.scalingY * dpr);
          for (let i = 0; i < op.numTicksX; i += 1) {
            const lineX = -op.pivotX + horSpacing * i;
            ctx.beginPath();
            fineMoveTo(ctx, lineX, -op.pivotY);
            fineLineTo(ctx, lineX, -op.pivotY + op.height);
            ctx.stroke();
          }

          ctx.lineWidth = o.gridLineWidth / (factors.scalingX * dpr);
          for (let i = 0; i < op.numTicksY; i += 1) {
            const lineY = -op.pivotY + vertSpacing * i;
            ctx.beginPath();
            fineMoveTo(ctx, -op.pivotX, lineY);
            fineLineTo(ctx, -op.pivotX + op.width, lineY);
            ctx.stroke();
          }

          ctx.restore();
          break;
        }

        case 'alpha':
          ctx.globalAlpha = op.alpha;
          break;

        default: {
          // 穷尽性检查：新增 op 忘了处理会在这里编译报错
          const exhaustive: never = op;
          throw new Error(`unknown operation: ${String(exhaustive)}`);
        }
      }
    }

    ctx.restore();
  }
}
