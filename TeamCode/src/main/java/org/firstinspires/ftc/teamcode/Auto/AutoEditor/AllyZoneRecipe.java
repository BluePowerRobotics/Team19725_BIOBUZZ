package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import java.util.ArrayList;
import java.util.List;

/**
 * 队友禁区配方（CONTRACT §5）。
 *
 * <pre>
 * { "id": 1, "name": "ally1", "startMs": 0, "endMs": 6000,
 *   "poly": [[-24,-25],[24,-25],[24,-1],[-24,-1]], "color": "#f59e0b" }
 * </pre>
 *
 * <p>坐标一律按<b>红队视角</b>存储，蓝队由执行器做中心对称
 * （{@code x → -x, y → -y}）得到，避免两份数据漂移。</p>
 */
public class AllyZoneRecipe {

    /** 稳定 id（与 {@code AutoParams.ALLY_ZONE_1..5} 对应）。 */
    public int id;

    /** 展示名（如 {@code "ally1"}）。 */
    public String name;

    /** 生效起点（毫秒）。 */
    public long startMs;

    /** 生效终点（毫秒）。 */
    public long endMs;

    /**
     * 多边形顶点，红队视角，单位英寸。
     *
     * <p>用 {@code List<double[]>} 而不是二维数组，是因为 Gson / 手写 JSON 都对
     * {@code List<double[]>} 更友好，且 Java 里 {@code new double[]{x, y}} 写起来更直观。</p>
     */
    public List<double[]> poly = new ArrayList<double[]>();

    /** 十六进制颜色（如 {@code "#f59e0b"}）。 */
    public String color;

    public AllyZoneRecipe() {
    }

    public AllyZoneRecipe(int id, String name, long startMs, long endMs, String color) {
        this.id = id;
        this.name = name;
        this.startMs = startMs;
        this.endMs = endMs;
        this.color = color;
    }

    // ---------- 查询 ----------

    /** 顶点数是否够构成多边形（≥ 3）。 */
    public boolean hasShape() {
        return poly != null && poly.size() >= 3;
    }

    /** 在 matchMs 时刻是否生效。 */
    public boolean activeAt(long matchMs) {
        return matchMs >= startMs && matchMs <= endMs;
    }

    /** 时间窗是否合法。 */
    public boolean hasValidWindow() {
        return endMs > startMs;
    }

    /** 追加一个顶点。 */
    public AllyZoneRecipe vertex(double x, double y) {
        if (poly == null) {
            poly = new ArrayList<double[]>();
        }
        poly.add(new double[]{x, y});
        return this;
    }

    /** 顶点数组（跳过非法项）。 */
    public double[][] polyArray() {
        List<double[]> points = new ArrayList<double[]>();
        if (poly != null) {
            for (int i = 0; i < poly.size(); i++) {
                double[] point = poly.get(i);
                if (point != null && point.length >= 2) {
                    points.add(point);
                }
            }
        }
        return points.toArray(new double[points.size()][]);
    }

    /**
     * 复制一份，可选做中心对称（蓝队视角）。
     *
     * @param mirror 为 true 时对 x / y 取反
     */
    public AllyZoneRecipe copy(boolean mirror) {
        AllyZoneRecipe result = new AllyZoneRecipe(id, name, startMs, endMs, color);
        double[][] points = polyArray();
        for (int i = 0; i < points.length; i++) {
            double x = points[i][0];
            double y = points[i][1];
            result.vertex(mirror ? -x : x, mirror ? -y : y);
        }
        return result;
    }

    @Override
    public String toString() {
        return "AllyZoneRecipe{" + id + " " + name + " [" + startMs + "," + endMs
                + "] " + (poly == null ? 0 : poly.size()) + "pts}";
    }
}
