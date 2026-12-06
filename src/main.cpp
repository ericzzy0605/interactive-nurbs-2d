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
#include"nurbs.h"

class ControlCanvas :public QWidget
{
public:
    ControlCanvas(){
        setWindowTitle("NURBS - Construct and Edit.");
        resize(800,600);//Set the size of the board.
        auto *modeBox=new QComboBox(this);
        modeBox->addItem("Construct");
        modeBox->addItem("Edit");
        modeBox->move(10,10);
        modeBox->adjustSize();

        auto *clearButton = new QPushButton("清空重置", this);
        clearButton->adjustSize();
        clearButton->move(modeBox->geometry().right() + 8, modeBox->y());

        auto *insertButton = new QPushButton("插入节点", this);
        insertButton->adjustSize();
        insertButton->move(clearButton->geometry().right() + 8, modeBox->y());
        insertButton->hide();  // 启动时处于构造模式

        auto *weightButton = new QPushButton("修改权重", this);
        weightButton->adjustSize();
        weightButton->move(insertButton->geometry().right() + 8, modeBox->y());
        weightButton->hide();  // 启动时处于构造模式
        
        //模式切换
        connect(modeBox, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                [this, modeBox, insertButton, weightButton](int index) {
            if (index == 0 && hasInsertedKnot) {
                QMessageBox::information(this, "模式切换",
                    "当前曲线已插入非均匀节点，继续添加控制点会破坏节点结构。\n如需重新绘制，请点击【清空重置】。");
                modeBox->setCurrentIndex(1);
                return;
            }
            mode = (index == 0) ? Mode::Construct : Mode::Edit;
            selectedPointIndex = -1;
            isDragging = false;
            insertButton->setVisible(mode == Mode::Edit);
            weightButton->setVisible(mode == Mode::Edit);
            update();
        });
        //清空重置
        connect(clearButton, &QPushButton::clicked, this, [this, modeBox]() {
            curve.clear();
            updateSampledPoints();
            hasInsertedKnot = false;
            selectedPointIndex = -1;
            isDragging = false;         
            modeBox->setCurrentIndex(0);
            update();
        });

        // 内部节点插入
        connect(insertButton, &QPushButton::clicked, this, [this]() {
            if (!curve.isValid()) {
                QMessageBox::information(this, "插入节点", "请先在构造模式下添加至少 4 个控制点。");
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
            updateSampledPoints();
            update();
        });

    }

protected:
    void mousePressEvent(QMouseEvent *event) override
    {
        if (event->button() != Qt::LeftButton) {
            return;
        }
        const QPointF pos = event->localPos();

        if (mode == Mode::Edit) {
            selectedPointIndex = findControlPointAt(pos);
            isDragging = (selectedPointIndex >= 0);
            update(); // 刷新选中高亮状态
            return;
        }

        // Construct 模式：避开顶栏并新增控制点
        if (pos.y() < 45) {
            return;
        }
        curve.addControlPoint(pos, 1.0);
        updateSampledPoints();
        qDebug() << curve.knotVector;
        update();
    }

    void mouseMoveEvent(QMouseEvent *event) override
    {
        if (mode == Mode::Edit && isDragging &&
            selectedPointIndex >= 0 && selectedPointIndex < curve.controlPoints.size()) {
            const double x = qBound(0.0, event->localPos().x(), static_cast<double>(width()));
            const double y = qBound(45.0, event->localPos().y(), static_cast<double>(height()));
            curve.controlPoints[selectedPointIndex] = QPointF(x, y);
            updateSampledPoints();
            update(); // 坐标更新后立即触发重绘曲线
        }
    }

    void mouseReleaseEvent(QMouseEvent *event) override
    {
        if (event->button() == Qt::LeftButton) {
            isDragging = false; // 结束拖动，但保留 selectedPointIndex 高亮
        }
    }
    void paintEvent(QPaintEvent *)override
    {
        QPainter painter(this);
        painter.fillRect(rect(),Qt::white);
        //Draw the scale.
        const double halfWidth = width()/2.0;
        const double halfHeight = height()/2.0;                
        painter.setPen(Qt::lightGray);
        painter.drawLine(QPointF(halfWidth, 0), QPointF(halfWidth, height()));
        painter.drawLine(QPointF(0, halfHeight), QPointF(width(), halfHeight));

        //Draw the Control Point and Line.
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setPen(Qt::black);
        for (int i = 1; i < curve.controlPoints.size(); ++i) {
            painter.drawLine(curve.controlPoints[i - 1], curve.controlPoints[i]);
        }
        
        if (sampledPoints.size() >= 2) {
            painter.setPen(Qt::blue);
            for (int i = 1; i < sampledPoints.size(); ++i) {
                painter.drawLine(sampledPoints[i - 1], sampledPoints[i]);
            }
        }
        for (int i = 0; i < curve.controlPoints.size(); ++i) {
            if (i == selectedPointIndex && mode == Mode::Edit) {
                painter.setPen(QPen(Qt::black, 1.5));
                painter.setBrush(Qt::yellow); // 选中点：黄底黑边、半径 6
                painter.drawEllipse(curve.controlPoints[i], 6.0, 6.0);
            } else {
                painter.setPen(Qt::NoPen);
                painter.setBrush(Qt::red);    // 普通点：红色实心、半径 4
                painter.drawEllipse(curve.controlPoints[i], 4.0, 4.0);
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

private:
    NurbsCurve curve;               // 曲线定义数据与几何算法
    QVector<QPointF> sampledPoints; // 屏幕显示采样点

    bool hasInsertedKnot = false;
    int selectedPointIndex = -1; // 当前选中的控制点下标，-1 表示未选中
    bool isDragging = false;     // 当前是否正按住左键拖动选中点    
    enum class Mode{
        Construct,
        Edit
    };
    Mode mode=Mode::Construct;

    // 查找距离 pos 最近且在拾取半径内的控制点下标，未命中返回 -1
    int findControlPointAt(const QPointF &pos) const
    {
        const double pickRadius = 10.0; // 比绘制半径 4.0 稍大，方便鼠标点击命中
        const double maxDistSq = pickRadius * pickRadius;
        int bestIndex = -1;
        double bestDistSq = maxDistSq;

        for (int i = 0; i < curve.controlPoints.size(); ++i) {
            const double dx = curve.controlPoints[i].x() - pos.x();
            const double dy = curve.controlPoints[i].y() - pos.y();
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

};

int main(int argc,char *argv[]){
    QApplication app(argc,argv);
    ControlCanvas canvas;
    canvas.show();
    return app.exec();
}
