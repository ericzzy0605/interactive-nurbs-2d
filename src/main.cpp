#include<QApplication>
#include<QMouseEvent>
#include<QWidget>
#include<QPointF>
#include<QPainter>
#include<QVector>
#include<QDebug>
#include<QComboBox>
#include<QStringList>
#include<QPushButton>
#include<QInputDialog>
#include<QMessageBox>
#include<QPixmap>
#include<QResizeEvent>
#include<QHBoxLayout>
#include<QVBoxLayout>
#include<QSignalBlocker>
#include<QLineF>
#include"nurbs.h"
#include<QWheelEvent>

class ControlCanvas :public QWidget
{
public:
    ControlCanvas(){
        setWindowTitle("NURBS - Construct, Edit and Interpolate.");
        resize(800,600);//Set the size of the board.
        auto *modeBox=new QComboBox(this);
        modeBox->addItem("Construct");
        modeBox->addItem("Edit");
        modeBox->addItem("Interpolate");

        auto *clearButton = new QPushButton("清空重置", this);

        auto *insertButton = new QPushButton("插入节点", this);
        insertButton->hide();  // 启动时处于构造模式

        auto *weightButton = new QPushButton("修改权重", this);
        weightButton->hide();  // 启动时处于构造模式

        // 视口缩放按钮组：[-] [100%] [+]
        auto *zoomOutButton = new QPushButton("-", this);
        zoomOutButton->setFixedWidth(30);

        zoomResetButton = new QPushButton("100%", this);
        zoomResetButton->setFixedWidth(58);

        auto *zoomInButton = new QPushButton("+", this);
        zoomInButton->setFixedWidth(30);

        // 顶部水平弹性工具栏布局：隐藏编辑按钮时右侧按钮自动贴合，无空白断层
        auto *rootLayout = new QVBoxLayout(this);
        rootLayout->setContentsMargins(10, 10, 10, 10);
        auto *topBar = new QHBoxLayout();
        topBar->setSpacing(8);
        topBar->addWidget(modeBox);
        topBar->addWidget(clearButton);
        topBar->addWidget(insertButton);
        topBar->addWidget(weightButton);
        topBar->addSpacing(12);
        topBar->addWidget(zoomOutButton);
        topBar->addWidget(zoomResetButton);
        topBar->addWidget(zoomInButton);
        topBar->addStretch();
        rootLayout->addLayout(topBar);
        rootLayout->addStretch();
        
        //模式切换
        connect(modeBox, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                [this, modeBox, insertButton, weightButton](int index) {
            auto revertModeBox = [this, modeBox]() {
                QSignalBlocker blocker(modeBox);
                int prevIdx = 0;
                if (mode == Mode::Edit) {
                    prevIdx = 1;
                } else if (mode == Mode::Interpolate) {
                    prevIdx = 2;
                }
                modeBox->setCurrentIndex(prevIdx);
            };

            if (index == 0) {
                if (!interpolatePoints.isEmpty()) {
                    QMessageBox::information(this, "模式切换",
                        "当前画布包含插值曲线数据，继续在构造模式加点会覆盖非均匀节点结构。\n如需重新正向构造，请点击【清空重置】。");
                    revertModeBox();
                    return;
                }
                if (hasInsertedKnot) {
                    QMessageBox::information(this, "模式切换",
                        "当前曲线已插入非均匀节点，继续添加控制点会破坏节点结构。\n如需重新绘制，请点击【清空重置】。");
                    revertModeBox();
                    return;
                }
            } else if (index == 2) {
                if (interpolatePoints.isEmpty() && !curve.controlPoints.isEmpty()) {
                    QMessageBox::information(this, "模式切换",
                        "当前画布已有构造曲线数据。\n如需进入插值模式，请先点击【清空重置】。");
                    revertModeBox();
                    return;
                }
                if (!interpolatePoints.isEmpty() && hasModifiedInEdit) {
                    QMessageBox::information(this, "模式切换",
                        "当前插值曲线已在 Edit 模式下手动修改过控制点、节点或权重，继续追加插值点会重置这些修改。\n如需重新插值，请点击【清空重置】。");
                    revertModeBox();
                    return;
                }
            }

            if (index == 0) {
                mode = Mode::Construct;
            } else if (index == 1) {
                mode = Mode::Edit;
            } else {
                mode = Mode::Interpolate;
            }
            selectedPointIndex = -1;
            isDragging = false;
            isPanning = false;
            unsetCursor();
            insertButton->setVisible(mode == Mode::Edit);
            weightButton->setVisible(mode == Mode::Edit);
            update();
        });
        //清空重置
        connect(clearButton, &QPushButton::clicked, this, [this, modeBox, insertButton, weightButton]() {
            const bool returnToInterpolate = (mode == Mode::Interpolate) || !interpolatePoints.isEmpty();
            curve.clear();
            interpolatePoints.clear();
            updateSampledPoints();
            hasInsertedKnot = false;
            hasModifiedInEdit = false;
            selectedPointIndex = -1;
            isDragging = false;
            isPanning = false;
            unsetCursor();

            mode = returnToInterpolate ? Mode::Interpolate : Mode::Construct;
            {
                QSignalBlocker blocker(modeBox);
                modeBox->setCurrentIndex(returnToInterpolate ? 2 : 0);
            }
            insertButton->setVisible(false);
            weightButton->setVisible(false);
            update();
        });

        // 内部节点插入
        connect(insertButton, &QPushButton::clicked, this, [this]() {
            if (!curve.isValid()) {
                QMessageBox::information(this, "插入节点", "请先在 Construct 或 Interpolate 模式下生成至少 4 个点的有效曲线。");
                return;
            }
            bool ok = false;
            const double u = QInputDialog::getDouble(
                this, "插入节点", "请输入内部节点值 u（0 < u < 1）", 0.5, 0.0, 1.0, 6, &ok);
            if (!ok) {
                return;  // 用户点了取消
            }
            if (u <= 0.0 || u >= 1.0) {
                QMessageBox::information(this, "插入节点", "内部节点值必须大于 0 且小于 1。");
                return;
            }
            if (curve.knotMultiplicity(u) >= curve.p) {
                QMessageBox::information(
                    this, "插入节点",
                    QString("节点 u = %1 的重数已达上限 p = %2，不能继续插入。").arg(u).arg(curve.p));
                return;
            }

            if (curve.insertKnot(u)) {
                hasInsertedKnot = true;
                hasModifiedInEdit = true;
                selectedPointIndex = -1;
                isDragging = false;
                updateSampledPoints();
                update();
            }
            qDebug() << curve.knotVector;
        });

        // 修改选中控制点的权重
        connect(weightButton, &QPushButton::clicked, this, [this]() {
            if (selectedPointIndex < 0 || selectedPointIndex >= curve.weights.size()) {
                QMessageBox::information(this, "修改权重", "请先点击画布选中一个控制点（黄色高亮）。");
                return;
            }
            bool ok = false;
            const double w = QInputDialog::getDouble(
                this, "修改权重",
                QString("请输入控制点 #%1 的正权重（w > 0）").arg(selectedPointIndex),
                curve.weights[selectedPointIndex], 0.0001, 1000.0, 4, &ok);
            if (!ok || w <= 0.0) {
                return;
            }
            curve.weights[selectedPointIndex] = w;
            hasModifiedInEdit = true;
            updateSampledPoints();
            update();
        });

        connect(zoomOutButton, &QPushButton::clicked, this, [this]() {
            applyZoom(zoomFactor / 1.15, QPointF(width() / 2.0, height() / 2.0));
        });
        connect(zoomInButton, &QPushButton::clicked, this, [this]() {
            applyZoom(zoomFactor * 1.15, QPointF(width() / 2.0, height() / 2.0));
        });
        connect(zoomResetButton, &QPushButton::clicked, this, [this]() {
            zoomFactor = 1.0;
            panOffset = QPointF(0.0, 0.0);
            zoomResetButton->setText("100%");
            rebuildGridCache();
            update();
        });

    }

protected:
    void mousePressEvent(QMouseEvent *event) override
    {
        const QPointF pos = event->localPos();

        if (mode == Mode::Construct) {
            // Construct 模式：左键按住拖动平移画布，右键点击新增控制点
            if (event->button() == Qt::LeftButton) {
                isPanning = true;
                lastPanPos = pos;
                setCursor(Qt::ClosedHandCursor);
            } else if (event->button() == Qt::RightButton) {
                if (pos.y() < 45) {
                    return;
                }
                curve.addControlPoint(screenToWorld(pos), 1.0);
                updateSampledPoints();
                qDebug() << curve.knotVector;
                update();
            }
            return;
        }

        if (mode == Mode::Interpolate) {
            // Interpolate 模式：左键按住拖动平移画布，右键点击新增插值型值点
            if (event->button() == Qt::LeftButton) {
                isPanning = true;
                lastPanPos = pos;
                setCursor(Qt::ClosedHandCursor);
            } else if (event->button() == Qt::RightButton) {
                if (pos.y() < 45) {
                    return;
                }
                const QPointF worldPt = screenToWorld(pos);
                if (!interpolatePoints.isEmpty() &&
                    QLineF(interpolatePoints.back(), worldPt).length() <= 1e-6) {
                    return;
                }
                interpolatePoints.append(worldPt);
                if (interpolatePoints.size() >= curve.p + 1) {
                    curve.cpInterConPoints(interpolatePoints);
                } else {
                    curve.clear();
                }
                updateSampledPoints();
                update();
            }
            return;
        }

        // Edit 模式：左键点中控制点则拖动该点；左键点空白处（或按右键）则拖动平移画布
        if (event->button() == Qt::LeftButton) {
            selectedPointIndex = findControlPointAt(pos);
            if (selectedPointIndex >= 0) {
                isDragging = true;
            } else {
                isPanning = true;
                lastPanPos = pos;
                setCursor(Qt::ClosedHandCursor);
            }
            update(); // 刷新选中高亮状态
        } else if (event->button() == Qt::RightButton) {
            isPanning = true;
            lastPanPos = pos;
            setCursor(Qt::ClosedHandCursor);
        }
    }

    void mouseMoveEvent(QMouseEvent *event) override
    {
        const QPointF pos = event->localPos();

        // 1. 平移画布视角
        if (isPanning) {
            panOffset += (pos - lastPanPos);
            lastPanPos = pos;
            rebuildGridCache();
            update();
            return;
        }

        // 2. Edit 模式下拖动选中的控制点
        if (mode == Mode::Edit && isDragging &&
            selectedPointIndex >= 0 && selectedPointIndex < curve.controlPoints.size()) {
            const double x = qBound(0.0, pos.x(), static_cast<double>(width()));
            const double y = qBound(45.0, pos.y(), static_cast<double>(height()));
            curve.controlPoints[selectedPointIndex] = screenToWorld(QPointF(x, y));
            hasModifiedInEdit = true;
            updateSampledPoints();
            update(); // 坐标更新后立即触发重绘曲线
        }
    }

    void mouseReleaseEvent(QMouseEvent *event) override
    {
        if (event->button() == Qt::LeftButton) {
            isDragging = false; // 结束控制点拖动，保留 selectedPointIndex 高亮
            if (isPanning) {
                isPanning = false;
                unsetCursor();
            }
        } else if (event->button() == Qt::RightButton) {
            if (isPanning) {
                isPanning = false;
                unsetCursor();
            }
        }
    }
    void resizeEvent(QResizeEvent *) override
    {
        rebuildGridCache();
    }
    void paintEvent(QPaintEvent *)override
    {
        QPainter painter(this);
        if (gridCache.isNull()) {
            rebuildGridCache();
        }
        painter.drawPixmap(0, 0, gridCache);

        // 1. 绘制控制多边形（绿黑色折线）
        painter.setRenderHint(QPainter::Antialiasing);
        const QColor polyGreenBlack(20, 52, 36);
        painter.setPen(QPen(polyGreenBlack, 1.2));
        for (int i = 1; i < curve.controlPoints.size(); ++i) {
            painter.drawLine(worldToScreen(curve.controlPoints[i - 1]),
                             worldToScreen(curve.controlPoints[i]));
        }

        // 2. 绘制 NURBS / B 样条曲线（蓝色）
        if (sampledPoints.size() >= 2) {
            painter.setPen(QPen(Qt::blue, 1.5));
            for (int i = 1; i < sampledPoints.size(); ++i) {
                painter.drawLine(worldToScreen(sampledPoints[i - 1]),
                                 worldToScreen(sampledPoints[i]));
            }
        }

        // 3. 绘制插值点（实心绿色圆点）、控制点（实心红色圆点）以及重合首尾点（左红右绿）
        const double ptRadius = 4.5;
        const QColor interpGreen(0, 170, 70);

        for (const QPointF &q : interpolatePoints) {
            bool coincidesWithCtrl = false;
            for (const QPointF &ctrl : curve.controlPoints) {
                if (QLineF(q, ctrl).length() <= 1e-6) {
                    coincidesWithCtrl = true;
                    break;
                }
            }
            if (!coincidesWithCtrl) {
                const QPointF sp = worldToScreen(q);
                painter.setPen(Qt::NoPen);
                painter.setBrush(interpGreen);
                painter.drawEllipse(sp, ptRadius, ptRadius);
            }
        }

        for (int i = 0; i < curve.controlPoints.size(); ++i) {
            const QPointF sp = worldToScreen(curve.controlPoints[i]);
            bool coincidesWithInterp = false;
            for (const QPointF &q : interpolatePoints) {
                if (QLineF(curve.controlPoints[i], q).length() <= 1e-6) {
                    coincidesWithInterp = true;
                    break;
                }
            }

            if (i == selectedPointIndex && mode == Mode::Edit) {
                painter.setPen(QPen(Qt::black, 1.5));
                painter.setBrush(Qt::yellow); // Edit 模式选中点：黄底黑边、半径 6
                painter.drawEllipse(sp, 6.0, 6.0);
            } else if (coincidesWithInterp) {
                // 首尾重合点（控制点与插值点同位置）：左半边红色，右半边绿色
                painter.setPen(Qt::NoPen);
                painter.setBrush(Qt::red);
                painter.drawEllipse(sp, ptRadius, ptRadius);
                const QRectF pieRect(sp.x() - ptRadius, sp.y() - ptRadius,
                                     2.0 * ptRadius, 2.0 * ptRadius);
                painter.setBrush(interpGreen);
                painter.drawPie(pieRect, -90 * 16, 180 * 16);
            } else {
                painter.setPen(Qt::NoPen);
                painter.setBrush(Qt::red);    // 普通控制点：红色实心
                painter.drawEllipse(sp, ptRadius, ptRadius);
            }
        }
        QStringList wValues;
        for (double w : curve.weights) {
            wValues.append(QString::number(w, 'g', 4));
        }
        QStringList values;
        for (double knot : curve.knotVector) {
            values.append(QString::number(knot, 'g', 5));
        }
        const QString text = "W = [" + wValues.join(",") + "]\nU = [" + values.join(",") + "]";
        painter.save();
        painter.resetTransform();
        painter.setPen(Qt::black);
        const QRect textArea = rect().adjusted(12, 12, -12, -12);
        painter.drawText(textArea, Qt::AlignRight | Qt::AlignBottom | Qt::TextWordWrap, text);
        painter.restore();
    }

    void wheelEvent(QWheelEvent *event) override
    {
        const int delta = event->angleDelta().y();
        if (delta == 0) {
            return;
        }
        const double factor = (delta > 0) ? 1.15 : (1.0 / 1.15);
        applyZoom(zoomFactor * factor, event->position());
    }

private:
    NurbsCurve curve;                  // 曲线定义数据与几何算法
    QVector<QPointF> interpolatePoints; // 插值模式下用户点击的型值点（世界坐标）
    QVector<QPointF> sampledPoints;    // 屏幕显示采样点
    QPixmap gridCache;                 // 离屏图层缓存：预渲染的白底、两级网格与坐标轴刻度
    double zoomFactor=1.0;
    QPointF panOffset{0.0,0.0};
    QPushButton *zoomResetButton = nullptr;
    bool isPanning=false;
    QPointF lastPanPos{0.0,0.0};


    bool hasInsertedKnot = false;
    bool hasModifiedInEdit = false; // 记录是否已在 Edit 模式手动调整过当前曲线
    int selectedPointIndex = -1;    // 当前选中的控制点下标，-1 表示未选中
    bool isDragging = false;        // 当前是否正按住左键拖动选中点    
    enum class Mode{
        Construct,
        Edit,
        Interpolate
    };
    Mode mode=Mode::Construct;

    // 以初始 800x600 窗口为基准 1.0，计算保持纵横比的等比缩放系数
    double viewScale() const{
        const double base = qMax(0.1, qMin(width() / 800.0, height() / 600.0));
        return base * zoomFactor;
    }

    // 世界坐标（中心原点，+x 向右，+y 向上） -> 屏幕像素坐标
    QPointF worldToScreen(const QPointF &worldPt) const{
        const double s = viewScale();
        const double cx = width() / 2.0 + panOffset.x();
        const double cy = height() / 2.0 + panOffset.y();
        return QPointF(cx + worldPt.x() * s, cy - worldPt.y() * s);
    }

    // 屏幕像素坐标 -> 世界坐标
    QPointF screenToWorld(const QPointF &screenPt) const{
        const double s = viewScale();
        const double cx = width() / 2.0 + panOffset.x();
        const double cy = height() / 2.0 + panOffset.y();
        return QPointF((screenPt.x() - cx) / s, (cy - screenPt.y()) / s);
    }

    void applyZoom(double newZoom, const QPointF &anchorScreen)
    {
        const QPointF anchorWorld = screenToWorld(anchorScreen);
        zoomFactor = qBound(0.2, newZoom, 10.0);

        const double s = viewScale();
        panOffset.setX(anchorScreen.x() - width() / 2.0 - anchorWorld.x() * s);
        panOffset.setY(anchorScreen.y() - height() / 2.0 + anchorWorld.y() * s);

        if (zoomResetButton) {
        zoomResetButton->setText(QString("%1%").arg(qRound(zoomFactor * 100.0)));
        }
        rebuildGridCache();
        update();
    }
    // 查找距离 pos 最近且在拾取半径内的控制点下标，未命中返回 -1
    int findControlPointAt(const QPointF &pos) const
    {
        const double pickRadius = 10.0; // 比绘制半径 4.0 稍大，方便鼠标点击命中
        const double maxDistSq = pickRadius * pickRadius;
        int bestIndex = -1;
        double bestDistSq = maxDistSq;

        for (int i = 0; i < curve.controlPoints.size(); ++i) {
            const QPointF sp = worldToScreen(curve.controlPoints[i]);
            const double dx = sp.x() - pos.x();
            const double dy = sp.y() - pos.y();
            const double distSq = dx * dx + dy * dy; // 用距离平方比较，免去开根号计算
            if (distSq <= bestDistSq) {
                bestDistSq = distSq;
                bestIndex = i;
            }
        }
        return bestIndex;
    }

    //更新采样点
    void updateSampledPoints()
    {
        if (!curve.isValid()) {
            sampledPoints.clear();
            return;
        }
        const int n = curve.controlPoints.size() - 1;
        const int segments = 200;
        sampledPoints.resize(segments + 1);
        const double uMin = curve.knotVector[curve.p];
        const double uMax = curve.knotVector[n + 1];

        for (int i = 0; i <= segments; ++i) {
            const double u = uMin + (uMax - uMin) * static_cast<double>(i) / segments;
            sampledPoints[i] = curve.computeCurvePoint(u);
        }
    }

    // 仅在窗口初始化或尺寸变化时重建一次静态背景网格缓存
    void rebuildGridCache()
    {
        if (width() <= 0 || height() <= 0) {
            return;
        }
        const qreal dpr = devicePixelRatioF();
        gridCache = QPixmap(qRound(width() * dpr), qRound(height() * dpr));
        gridCache.setDevicePixelRatio(dpr);
        gridCache.fill(Qt::white);

        QPainter p(&gridCache);
        const double cx = width() / 2.0 + panOffset.x();
        const double cy = height() / 2.0 + panOffset.y();
        const double s = viewScale();

        int majorStep = 1000;
        for (int candidate : {10, 20, 50, 100, 200, 500, 1000}) {
            if (candidate * s >= 75.0) {
                majorStep = candidate;
                break;
            }
        }
        const int minorStep = majorStep / 5;

        // 1. 次网格线
        p.setPen(QColor(243, 245, 248));
        for (int w = minorStep; cx + w * s < width() || cx - w * s > 0; w += minorStep) {
            if (w % majorStep == 0) {
                continue;
            }
            p.drawLine(qRound(cx + w * s), 0, qRound(cx + w * s), height());
            p.drawLine(qRound(cx - w * s), 0, qRound(cx - w * s), height());
        }
        for (int w = minorStep; cy + w * s < height() || cy - w * s > 0; w += minorStep) {
            if (w % majorStep == 0) {
                continue;
            }
            p.drawLine(0, qRound(cy + w * s), width(), qRound(cy + w * s));
            p.drawLine(0, qRound(cy - w * s), width(), qRound(cy - w * s));
        }

        // 2. 主网格线
        p.setPen(QColor(222, 226, 232));
        for (int w = majorStep; cx + w * s < width() || cx - w * s > 0; w += majorStep) {
            p.drawLine(qRound(cx + w * s), 0, qRound(cx + w * s), height());
            p.drawLine(qRound(cx - w * s), 0, qRound(cx - w * s), height());
        }
        for (int w = majorStep; cy + w * s < height() || cy - w * s > 0; w += majorStep) {
            p.drawLine(0, qRound(cy + w * s), width(), qRound(cy + w * s));
            p.drawLine(0, qRound(cy - w * s), width(), qRound(cy - w * s));
        }

        // 3. 中心十字主轴与世界坐标刻度读数
        p.setPen(QColor(185, 192, 200));
        p.drawLine(qRound(cx), 0, qRound(cx), height());
        p.drawLine(0, qRound(cy), width(), qRound(cy));

        p.setPen(QColor(140, 148, 158));
        for (int w = majorStep; cx + w * s < width() || cx - w * s > 0; w += majorStep) {
            p.drawText(qRound(cx + w * s) + 3, qRound(cy) - 4, QString::number(w));
            p.drawText(qRound(cx - w * s) + 3, qRound(cy) - 4, QString::number(-w));
        }
        for (int w = majorStep; cy + w * s < height() || cy - w * s > 0; w += majorStep) {
            p.drawText(qRound(cx) + 4, qRound(cy - w * s) - 3, QString::number(w));
            p.drawText(qRound(cx) + 4, qRound(cy + w * s) - 3, QString::number(-w));
        }
    }

};

int main(int argc,char *argv[]){
    QApplication app(argc,argv);
    ControlCanvas canvas;
    canvas.show();
    return app.exec();
}
