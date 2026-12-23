#pragma once
#include <QPointF>
#include <QVector>
#include <QLineF>
#include <Eigen/Dense>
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

    // 查找参数 u 所在的非空节点区间下标 span（直接复用通用区间查找函数）
    int findknot(double u) const
    {
        const int n = controlPoints.size() - 1;
        if (n < p || knotVector.size() != n + p + 2) {
            return -1;
        }
        return findknotIndex(u, knotVector);
    }

    // 计算参数 u 处的有理 NURBS 曲线点（直接复用通用基函数求值函数）
    QPointF computeCurvePoint(double u) const
    {
        if (weights.size() != controlPoints.size()) {
            return {};
        }
        const int span = findknot(u);
        if (span < 0) {
            return {};
        }

        const QVector<double> basis = computeBasis(u, span, knotVector);

        QPointF point(0.0, 0.0);
        double sumweights = 0.0;
        for (int r = 0; r <= p; ++r) {
            const int idx = span - p + r;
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
    // 弦长参数化：单次求每段弦长并缓存前缀和，避免重复开方运算
    QVector<double> computeChordKnots(const QVector<QPointF> &interpolatePoints) const
    {
        const int n = interpolatePoints.size() - 1;
        if (n < 1) {
            return {};
        }
        QVector<double> u(n + 1, 0.0);
        double dist = 0.0;
        for (int i = 1; i <= n; ++i) {
            dist += QLineF(interpolatePoints[i - 1], interpolatePoints[i]).length();
            u[i] = dist; // 直接暂存前缀累计弦长
        }
        if (dist <= 1e-12) {
            return {};
        }
        for (int i = 1; i < n; ++i) {
            u[i] /= dist; // 归一化至 (0, 1)，无需二次计算 QLineF::length()
        }
        u[n] = 1.0;
        return u;
    }

    // 均值法（Averaging）：直接基于已算好的参数向量 _u 生成夹持节点向量，避免重复调用 computeChordKnots
    QVector<double> computeInpltKnot(const QVector<double> &_u) const
    {
        const int n = _u.size() - 1;
        if (n < p) {
            return {};
        }
        const int m = n + p + 1; // 最后一个节点下标，总长度为 n + p + 2
        QVector<double> u(m + 1, 0.0);
        for (int i = m - p; i <= m; ++i) {
            u[i] = 1.0;
        }
        for (int i = p + 1; i < m - p; ++i) {
            double sum = 0.0;
            for (int j = 0; j <= p - 1; ++j) {
                sum += _u[i - p + j];
            }
            u[i] = sum / p;
        }
        return u;
    }

    // 在给定节点向量 u 中查找参数 u0 所在的节点区间下标
    int findknotIndex(double u0, const QVector<double> &u) const
    {
        const int n = u.size() - p - 2; // 最后一个控制点下标
        if (n < p) {
            return -1;
        }
        if (u0 == u[n + 1]) {
            return n;
        }
        for (int i = p; i <= n; ++i) {
            if (u0 >= u[i] && u0 < u[i + 1]) {
                return i;
            }
        }
        return -1;
    }

    // 根据已知的区间下标 span，计算参数 u0 处的 p + 1 个非零 B 样条基函数值（避免内部重复查找 span）
    QVector<double> computeBasis(double u0, int span, const QVector<double> &knots) const
    {
        QVector<double> basis(p + 1, 0.0);
        if (span < 0) {
            return basis;
        }
        basis[0] = 1.0;
        for (int d = 1; d <= p; ++d) {
            double carry = 0.0;
            for (int r = 0; r < d; ++r) {
                const double left = knots[span + r + 1 - d];
                const double right = knots[span + r + 1];
                const double term = basis[r] / (right - left);
                basis[r] = carry + (right - u0) * term;
                carry = (u0 - left) * term;
            }
            basis[d] = carry;
        }
        return basis;
    }

    // 全局曲线插值：根据型值点列反求控制点，并同步更新当前曲线成员
    QVector<QPointF> cpInterConPoints(const QVector<QPointF> &rawInterpolatePoints)
    {
        // 过滤连续重合点，保证弦长严格递增、系数矩阵非奇异
        QVector<QPointF> interpolatePoints;
        interpolatePoints.reserve(rawInterpolatePoints.size());
        for (const QPointF &pt : rawInterpolatePoints) {
            if (interpolatePoints.isEmpty() ||
                QLineF(interpolatePoints.back(), pt).length() > 1e-9) {
                interpolatePoints.append(pt);
            }
        }

        const int n = interpolatePoints.size() - 1;
        if (n < p) {
            return {};
        }
        const QVector<double> _u = computeChordKnots(interpolatePoints);
        if (_u.isEmpty()) {
            return {};
        }
        const QVector<double> u = computeInpltKnot(_u);
        if (u.isEmpty()) {
            return {};
        }

        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n + 1, n + 1);
        Eigen::VectorXd bx = Eigen::VectorXd::Zero(n + 1);
        Eigen::VectorXd by = Eigen::VectorXd::Zero(n + 1);

        for (int i = 1; i < n; ++i) {
            const int span = findknotIndex(_u[i], u);
            const QVector<double> basis = computeBasis(_u[i], span, u);
            for (int j = 0; j <= p; ++j) {
                A(i, span - p + j) = basis[j];
            }
        }
        A(0, 0) = 1.0;
        A(n, n) = 1.0;

        for (int i = 0; i <= n; ++i) {
            bx(i) = interpolatePoints[i].x();
            by(i) = interpolatePoints[i].y();
        }

        const Eigen::PartialPivLU<Eigen::MatrixXd> lu = A.partialPivLu();
        const Eigen::VectorXd x = lu.solve(bx);
        const Eigen::VectorXd y = lu.solve(by);

        QVector<QPointF> newCtrlPts(n + 1);
        for (int i = 0; i <= n; ++i) {
            newCtrlPts[i] = QPointF(x(i), y(i));
        }

        controlPoints = newCtrlPts;
        weights.fill(1.0, n + 1);
        knotVector = u;
        return controlPoints;
    }
};