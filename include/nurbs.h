#pragma once
#include <QPointF>
#include <QVector>
#include <cmath>

struct NurbsCurve
{
    int p = 3; // 默认三次曲线，测试二次圆弧时可设为 2
    QVector<QPointF> controlPoints;
    QVector<double> weights;
    QVector<double> knotVector;

    // 清空曲线定义数据
    void clear()
    {
        controlPoints.clear();
        weights.clear();
        knotVector.clear();
    }

    // 检查当前曲线数据结构是否完整合法（点数、权重正性、节点长度与非递减性）
    bool isValid() const
    {
        const int n = controlPoints.size() - 1;
        if (p < 1 || n < p) {
            return false;
        }
        if (weights.size() != n + 1 || knotVector.size() != n + p + 2) {
            return false;
        }
        for (double w : weights) {
            if (w <= 0.0) {
                return false;
            }
        }
        for (int i = 0; i + 1 < knotVector.size(); ++i) {
            if (knotVector[i] > knotVector[i + 1]) {
                return false;
            }
        }
        return knotVector[p] < knotVector[n + 1];
    }

    // 构造阶段：新增控制点（默认权重 1.0）并重算夹持均匀节点向量
    void addControlPoint(const QPointF &pt, double w = 1.0)
    {
        controlPoints.append(pt);
        weights.append(w);
        knotVector = computeKnots(controlPoints);
    }

    // 计算夹持均匀节点向量（仅用于构造阶段）
    QVector<double> computeKnots(const QVector<QPointF>& points) const
    {
        const int degree = p;
        const int n = points.size() - 1;  // 最后一个控制点的下标
        if (n < degree) {
            return {};
        }
        QVector<double> knots(n + degree + 2, 0.0);
        for (int i = 1; i <= n - degree; ++i) {
            knots[i + degree] = static_cast<double>(i) / (n - degree + 1);
        }
        for (int i = n + 1; i < knots.size(); ++i) {
            knots[i] = 1.0;
        }
        return knots;
    }

    // 查找参数 u 所在的非空节点区间下标 span
    int findknot(double u) const
    {
        const int n = controlPoints.size() - 1;
        if (n < p || knotVector.size() != n + p + 2) {
            return -1;
        }
        if (u == knotVector[n + 1]) {
            return n;
        }
        for (int i = p; i <= n; ++i) {
            if (knotVector[i] <= u && u < knotVector[i + 1]) {
                return i;
            }
        }
        return -1;
    }

    // 计算参数 u 处的有理 NURBS 曲线点
    QPointF computeCurvePoint(double u) const
    {
        if (weights.size() != controlPoints.size()) {
            return {};
        }
        const int span = findknot(u);
        if (span < 0) {
            return {};
        }

        const int degree = p;
        QVector<double> basis(degree + 1, 0.0);
        basis[0] = 1.0;

        for (int d = 1; d <= degree; ++d) {
            double carry = 0.0;
            for (int r = 0; r < d; ++r) {
                const double left = knotVector[span + r + 1 - d];
                const double right = knotVector[span + r + 1];
                const double term = basis[r] / (right - left);
                basis[r] = carry + (right - u) * term;
                carry = (u - left) * term;
            }
            basis[d] = carry;
        }

        QPointF point(0.0, 0.0);
        double sumweights = 0.0;
        for (int r = 0; r <= degree; ++r) {
            const int idx = span - degree + r;
            point += basis[r] * controlPoints[idx] * weights[idx];
            sumweights += basis[r] * weights[idx];
        }
        if (sumweights <= 0.0) {
            return {};
        }
        return point / sumweights;
    }

    // 基于插入前的旧 knotVector，在齐次坐标下更新控制点与权重
    void cpInsertControlpoints(double u, int span)
    {
        const int n = controlPoints.size() - 1;
        QVector<QPointF> newPoints(n + 2);
        QVector<double> newWeights(n + 2);
        for (int i = 0; i <= n + 1; ++i) {
            if (i <= span - p) {
                newPoints[i] = controlPoints[i];
                newWeights[i] = weights[i];
            } else if (i >= span + 1) {
                newPoints[i] = controlPoints[i - 1];
                newWeights[i] = weights[i - 1];
            } else {
                const double alpha = (u - knotVector[i]) / (knotVector[i + p] - knotVector[i]);
                newWeights[i] = alpha * weights[i] + (1.0 - alpha) * weights[i - 1];
                newPoints[i] = alpha * controlPoints[i] * weights[i]
                             + (1.0 - alpha) * controlPoints[i - 1] * weights[i - 1];
                newPoints[i] = newPoints[i] / newWeights[i];
            }
        }
        controlPoints = newPoints;
        weights = newWeights;
    }

    // 统计参数 u 在当前 knotVector 中已出现的次数（原重数 s）
    int knotMultiplicity(double u, double tol = 1e-9) const
    {
        int s = 0;
        int n=knotVector.size()-1;
        for (int i=0;i<=n;++i){
            if(std::abs(u-knotVector[i])<=tol){
                ++s;
            }
        }
        return s;
    }

    // 内部节点插入统一接口：合法则细化曲线并返回 true；非法则保持原数据不变并返回 false
    bool insertKnot(double u, double tol = 1e-9)
    {
        if (!isValid()) {
            return false;
        }
        const int n = controlPoints.size() - 1;

        // 1. 检查 u 是否严格位于有效内部参数开区间 (knotVector[p], knotVector[n + 1]) 内
        if (u <= knotVector[p] + tol || u >= knotVector[n + 1] - tol) {
            return false;
        }

        // 若 u 与某个已有内部节点在浮点容差内相等，对齐到该节点值以保证插入后严格非递减
        for (int i = p + 1; i <= n; ++i) {
            if (std::abs(knotVector[i] - u) <= tol) {
                u = knotVector[i];
                break;
            }
        }

        // 2. 检查原重数 s：插入后重数 s + 1 不能超过次数 p（需你补全上方 knotMultiplicity 的循环）
        if (knotMultiplicity(u, tol) >= p) {
            return false;
        }

        const int span = findknot(u);
        if (span < 0) {
            return false;
        }
        cpInsertControlpoints(u, span);
        knotVector.insert(span + 1, u);
        return true;
    }
};