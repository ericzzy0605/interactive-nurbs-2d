#include "nurbs.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

// 计算控制点坐标尺度，用于按比例设定浮点误差阈值
double computeCoordScale(const NurbsCurve &curve)
{
    double scale = 1.0;
    for (const QPointF &pt : curve.controlPoints) {
        scale = std::max(scale, std::abs(pt.x()));
        scale = std::max(scale, std::abs(pt.y()));
    }
    return scale;
}

// 检查两条曲线的定义数据是否完全一致（用于验证非法输入被拒绝后数据未被破坏）
bool isSameCurveData(const NurbsCurve &a, const NurbsCurve &b)
{
    return a.p == b.p &&
           a.controlPoints == b.controlPoints &&
           a.weights == b.weights &&
           a.knotVector == b.knotVector;
}

// 构造同参数比对的取样集合：包含端点、插入值及其两侧、以及各非零节点区间内部的非对称分点
QVector<double> collectTestParams(const NurbsCurve &curve, double insertedU)
{
    QVector<double> params;
    const int n = curve.controlPoints.size() - 1;
    const double uMin = curve.knotVector[curve.p];
    const double uMax = curve.knotVector[n + 1];

    // 1. 首尾端点与刚插入的节点值
    params.append(uMin);
    params.append(uMax);
    params.append(insertedU);

    // 2. 插入值紧邻左右两侧
    const double eps = 1e-6 * (uMax - uMin);
    if (insertedU - eps > uMin) {
        params.append(insertedU - eps);
    }
    if (insertedU + eps < uMax) {
        params.append(insertedU + eps);
    }

    // 3. 遍历每个非零节点区间 [u_i, u_{i+1})，取非对称比例内点
    const double ratios[] = {0.23, 0.50, 0.79};
    for (int i = curve.p; i <= n; ++i) {
        const double left = curve.knotVector[i];
        const double right = curve.knotVector[i + 1];
        if (left < right) {
            for (double r : ratios) {
                params.append(left + (right - left) * r);
            }
        }
    }
    return params;
}

// 通用验证助手：对 curve 执行一次合法内部节点插入 u，并同时检查【结构性质】与【几何同参数点距】
bool verifyValidInsertion(NurbsCurve &curve, double u, const std::string &label)
{
    const NurbsCurve oldCurve = curve; // 插入前保存原曲线快照
    const int oldMult = oldCurve.knotMultiplicity(u);

    if (!curve.insertKnot(u)) {
        std::cout << "[FAIL] " << label << ": insertKnot(" << u << ") 意外返回 false\n";
        return false;
    }

    // 1. 结构检查：次数不变，控制点/权重/节点数各 +1，节点非递减，目标节点重数 +1
    const bool structOk =
        curve.isValid() &&
        curve.p == oldCurve.p &&
        curve.controlPoints.size() == oldCurve.controlPoints.size() + 1 &&
        curve.weights.size() == oldCurve.weights.size() + 1 &&
        curve.knotVector.size() == oldCurve.knotVector.size() + 1 &&
        curve.knotMultiplicity(u) == oldMult + 1;

    if (!structOk) {
        std::cout << "[FAIL] " << label << ": 插入后结构性质不满足\n";
        return false;
    }

    // 2. 几何检查：在插入前后的两条曲线上对相同参数求值，记录最大欧氏距离 maxDist
    const QVector<double> params = collectTestParams(curve, u);
    double maxDist = 0.0;

    for (double t : params) {
        
        double dist=std::hypot(oldCurve.computeCurvePoint(t).x()-curve.computeCurvePoint(t).x(),
        oldCurve.computeCurvePoint(t).y()-curve.computeCurvePoint(t).y());
        maxDist=std::max(maxDist,dist);
        (void)t;
    }

    const double tol = 1e-11 * computeCoordScale(oldCurve);
    const bool geomOk = (maxDist <= tol);
    std::cout << (geomOk ? "[PASS] " : "[FAIL] ") << label
              << " | 插入 u = " << u
              << " | 重数 " << oldMult << " -> " << curve.knotMultiplicity(u)
              << " | 最大同参数点距 maxDist = " << std::scientific << std::setprecision(3) << maxDist
              << std::defaultfloat << "\n";
    return geomOk;
}

// ==================== 算例 1：三次曲线 + 全 1 权重 ====================
bool testCase1_AllOneWeights()
{
    std::cout << "\n--- 算例 1: 三次曲线全 1 权重测试 ---\n";
    NurbsCurve curve;
    curve.p = 3;
    curve.addControlPoint(QPointF(0.0, 0.0));
    curve.addControlPoint(QPointF(120.0, 260.0));
    curve.addControlPoint(QPointF(280.0, 40.0));
    curve.addControlPoint(QPointF(450.0, 300.0));
    curve.addControlPoint(QPointF(600.0, 80.0));

    bool ok = true;
    ok = verifyValidInsertion(curve, 0.25, "全1权重-插入0.25") && ok;
    ok = verifyValidInsertion(curve, 0.70, "全1权重-插入0.70") && ok;

    // 检查全 1 权重插入后权重是否仍然全为 1
    for (double w : curve.weights) {
        if (std::abs(w - 1.0) > 1e-12) {
            std::cout << "[FAIL] 全 1 权重插入后出现非 1 权重: " << w << "\n";
            ok = false;
        }
    }
    return ok;
}

// ==================== 算例 2：二次有理四分之一单位圆 ====================
bool testCase2_QuarterCircle()
{
    std::cout << "\n--- 算例 2: 二次有理四分之一单位圆测试 ---\n";
    NurbsCurve curve;

    curve.p = 2;
    curve.addControlPoint(QPointF(1.0, 0.0));
    curve.addControlPoint(QPointF(1.0, 1.0));
    curve.addControlPoint(QPointF(0.0, 1.0));
    curve.weights[1]=std::sqrt(2)/2;
    curve.knotVector={0,0,0,1,1,1};
    bool ok=true;
    ok=verifyValidInsertion(curve, 0.3, "四分之一单位圆-插入0.3") && ok;
    ok=verifyValidInsertion(curve, 0.7, "四分之一单位圆-插入0.7") && ok;
    double maxCircleErr = 0.0;
    for (int i = 0; i <= 50; ++i) {
        const double u = static_cast<double>(i) / 50.0;
        const QPointF pt = curve.computeCurvePoint(u);
        const double err = std::abs(pt.x() * pt.x() + pt.y() * pt.y() - 1.0);
        maxCircleErr = std::max(maxCircleErr, err);
    }
    if (maxCircleErr > 1e-12) {
        std::cout << "[FAIL] 单位圆方程误差过大: " << maxCircleErr << "\n";
        ok = false;
    } else {
        std::cout << "[PASS] 单位圆方程 x^2+y^2=1 校验通过 | maxErr = "
                  << std::scientific << maxCircleErr << std::defaultfloat << "\n";
    }

    return ok;
}

// ==================== 算例 3 & 4：重复插入、重数上限与越界拒绝 ====================
bool testCase3And4_MultiplicityAndBoundary()
{
    std::cout << "\n--- 算例 3 & 4: 已有节点重复插入与非法输入拒绝测试 ---\n";
    NurbsCurve curve;
    curve.p = 3;
    curve.addControlPoint(QPointF(0.0, 0.0));
    curve.addControlPoint(QPointF(100.0, 200.0));
    curve.addControlPoint(QPointF(250.0, 220.0));
    curve.addControlPoint(QPointF(400.0, 50.0));
    curve.addControlPoint(QPointF(520.0, 180.0));
    // 此时 5 个控制点的初始均匀节点向量为 [0, 0, 0, 0, 0.5, 1, 1, 1, 1]，0.5 的初始重数为 1

    bool ok = true;

        // (1) 对已有内部节点 u = 0.5 连续合法插入 2 次（重数 1 -> 2 -> 3，达到上限 p = 3）
    ok = verifyValidInsertion(curve, 0.5, "重复插入0.5-第1次") && ok;
    ok = verifyValidInsertion(curve, 0.5, "重复插入0.5-第2次(达重数上限)") && ok;

    // 附加几何性质核对：内部节点重数达到 p 时，曲线在该参数处应精确经过对应控制点
    const int spanAtHalf = curve.findknot(0.5);
    const QPointF cHalf = curve.computeCurvePoint(0.5);
    const QPointF ctrlAtHalf = curve.controlPoints[spanAtHalf - curve.p];
    const double interpErr = std::hypot(cHalf.x() - ctrlAtHalf.x(), cHalf.y() - ctrlAtHalf.y());
    if (interpErr > 1e-11 * computeCoordScale(curve)) {
        std::cout << "[FAIL] 重数达 p 时曲线未插值对应控制点, err = " << interpErr << "\n";
        ok = false;
    }

    // (2) 保存当前完整曲线快照
    const NurbsCurve snapshot = curve;

    // (3) 依次测试非法输入：第 3 次再插 0.5（超重数上限 p=3），以及端点/越界参数
    const double invalidParams[] = {0.5, -0.2, 0.0, 1.0, 1.2};
    for (double badU : invalidParams) {
        const bool accepted = curve.insertKnot(badU);
        const bool intact = isSameCurveData(curve, snapshot);
        if (accepted || !intact) {
            std::cout << "[FAIL] 非法参数 u = " << badU
                      << " 未被正确拒绝或破坏了原曲线数据\n";
            ok = false;
        } else {
            std::cout << "[PASS] 非法参数 u = " << badU
                      << " 已被拒绝，且原曲线数据保持完整\n";
        }
    }

    return ok;
}

// ==================== 算例 5：全局三次 B 样条精确插值 ====================
bool testCase5_GlobalInterpolation()
{
    std::cout << "\n--- 算例 5: 全局控制点反算插值测试 ---\n";
    const QVector<QPointF> dataPts = {
        QPointF(-300.0, -50.0),
        QPointF(-210.0, 140.0),
        QPointF(-80.0, -120.0),
        QPointF(30.0, 180.0),
        QPointF(150.0, 60.0),
        QPointF(260.0, -90.0),
        QPointF(340.0, 110.0)
    };

    NurbsCurve curve;
    curve.p = 3;
    const QVector<QPointF> ctrlPts = curve.cpInterConPoints(dataPts);
    if (ctrlPts.size() != dataPts.size() || !curve.isValid()) {
        std::cout << "[FAIL] 插值后曲线结构无效\n";
        return false;
    }

    const QVector<double> uParams = curve.computeChordKnots(dataPts);
    double maxInterpErr = 0.0;
    for (int i = 0; i < dataPts.size(); ++i) {
        const QPointF evaluated = curve.computeCurvePoint(uParams[i]);
        const double err = std::hypot(evaluated.x() - dataPts[i].x(),
                                      evaluated.y() - dataPts[i].y());
        maxInterpErr = std::max(maxInterpErr, err);
    }

    const double tol = 1e-11 * computeCoordScale(curve);
    const bool ok = (maxInterpErr <= tol);
    std::cout << (ok ? "[PASS] " : "[FAIL] ")
              << "全局插值 7 个非均匀型值点 | 最大插值误差 maxErr = "
              << std::scientific << std::setprecision(3) << maxInterpErr
              << std::defaultfloat << "\n";
    return ok;
}

} // namespace

int main()
{
    bool allPassed = true;
    allPassed = testCase1_AllOneWeights() && allPassed;
    allPassed = testCase2_QuarterCircle() && allPassed;
    allPassed = testCase3And4_MultiplicityAndBoundary() && allPassed;
    allPassed = testCase5_GlobalInterpolation() && allPassed;

    std::cout << "\n========================================\n";
    std::cout << (allPassed ? "全部已启用测试通过 (ALL PASSED)" : "存在未通过的测试项 (SOME FAILED)") << "\n";
    std::cout << "========================================\n";
    return allPassed ? 0 : 1;
}
