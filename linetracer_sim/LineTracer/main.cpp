#define LINE_SIM
#include "../main/main.c"
#include <QtWidgets>
#include <cmath>

class Track : public QWidget {
public:
    Controller controller;
    QImage map{820,1140,QImage::Format_RGB32};
    static constexpr double axle=52, reach=36, pitch=7;
    QPointF center{225,748-reach};
    double angle=0;
    static constexpr double motorTau=0.3; // seconds; assumed motor time constant
    double leftVelocity=0, rightVelocity=0;
    int ms=0;
    bool ledOn(int channel) const { return !(controller.PORTA & (1U << channel)); }
    Track() {
        map.fill(Qt::white);
        QPainter p(&map);
        p.setRenderHint(QPainter::Antialiasing);
        const QColor ink("#161f2c");
        p.setPen(QPen(ink,11,Qt::SolidLine,Qt::FlatCap,Qt::MiterJoin));
        QPainterPath path;
        path.moveTo(225,748);
        path.cubicTo(225,810,225,880,358,923);
        path.moveTo(299,898);
        path.cubicTo(345,895,430,767,469,925);
        path.cubicTo(502,1040,564,994,616,913);
        path.cubicTo(657,855,645,806,645,748);
        path.moveTo(444,974);
        path.quadTo(510,995,540,993);
        path.moveTo(645,490); path.lineTo(645,196);
        path.moveTo(645,306); path.lineTo(504,306); path.lineTo(504,213); path.lineTo(231,213);
        p.drawPath(path);
        p.drawLine(605,196,685,196);
        p.drawLine(386,167,386,250);
        p.drawLine(231,143,231,289);
        p.drawEllipse(QRectF(139,289,182,147));
        p.drawLine(225,436,225,716);
        p.drawLine(161,537,287,537);
        p.drawLine(165,716,286,716);
        p.drawLine(172,748,274,748);
        p.fillRect(595,485,100,269,ink);
        p.fillRect(638,495,14,248,Qt::white);
        p.end();
    }
    // ADC enabled at t=0. The first conversion takes 25 clocks, later ones 13.
    static constexpr int adcClockUs = 128 * 1000000LL / F_CPU;
    struct AdcScan {
        qint64 nextUs = 25 * adcClockUs;
    } adc;
    void conversionComplete(){
        double offset=(3.5-controller.channel)*pitch;
        QPoint pt=(center+QPointF(offset*cos(angle)-reach*sin(angle),
                                  offset*sin(angle)+reach*cos(angle))).toPoint();
        bool dark=map.valid(pt) && qGray(map.pixel(pt))<128;
        controller.conversion(dark ? 0 : 1023);
        adc.nextUs+=13*adcClockUs;
    }
    static double speed(int pwm){
        // Map units per second, calibrated over the 269-unit inverted strip.
        return std::copysign(qBound(0,std::abs(pwm)-100,150)*269./700.,pwm);
    }
    bool outside() const {
        return !QRectF(50,95,720,950).contains(center);
    }
    void tick(){
        qint64 cursor=ms*1000LL;
        const qint64 end=cursor+5000;
        controller.tick(uint16_t(cursor/64),ms==0 && controller.ctr==0);
        qint64 nextMillisecond = cursor + 1000;
        while(cursor < end){
            const qint64 eventUs = qMin(nextMillisecond, adc.nextUs);
            moveFor((eventUs-cursor)*1e-6);
            cursor = eventUs;
            if(cursor == nextMillisecond){
                controller.millisecond_tick();
                nextMillisecond += 1000;
            }
            if(cursor == adc.nextUs) conversionComplete();
        }
        ms+=5;
    }
    void moveFor(double seconds){
        if(seconds<=0) return;
        // First-order motor response; integrate wheel speed over this interval.
        const double alpha=-std::expm1(-seconds/motorTau);
        auto averageSpeed=[&](double target, double &velocity){
            const double initial=velocity;
            velocity += alpha*(target-initial);
            return target+(initial-target)*motorTau*alpha/seconds;
        };
        const double l=averageSpeed(speed(controller.applied_left),leftVelocity);
        const double r=averageSpeed(speed(controller.applied_right),rightVelocity);
        // Screen y grows downward. Positive rotation turns down toward screen left.
        double turn=(l-r)*seconds/axle;
        double distance=(l+r)*seconds/2;
        if(turn!=0) distance*=sin(turn/2)/(turn/2);
        center+=distance*QPointF(-sin(angle+turn/2),cos(angle+turn/2));
        angle+=turn;
    }
    void reset(){
        controller=Controller{};
        center={225,748-reach}; angle=0; ms=0;
        leftVelocity=rightVelocity=0;
        adc=AdcScan{};
    }
    void jumpToNextSection(){
        if(controller.ctr >= FINISH_CTR) return;
        // Coordinates refer to the front sensor row, angles to forward travel.
        struct Entry { QPointF sensor; double degrees; };
        static const Entry entries[] = {
            {{225,748},0}, {{225,756},0}, {{645,739},180}, {{645,478},180},
            {{386,213},90}, {{231,221},0}, {{225,545},0}, {{225,716},0}
        };
        // Move the virtual robot, then notify the controller of its section.
        const int next=controller.ctr+1;
        const Entry &entry=entries[next];
        angle=qDegreesToRadians(entry.degrees);
        center=entry.sensor-reach*QPointF(-sin(angle),cos(angle));
        leftVelocity=rightVelocity=0;
        controller.notify_section_position(uint8_t(next), uint16_t(ms*1000LL/64));
        // Replace the old location's partial scan with a snapshot at rest.
        adc=AdcScan{};
        for(int i=0;i<16;i++) conversionComplete();
        adc.nextUs=ms*1000LL+13*adcClockUs;
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(),Qt::white);
        const double s = qMin(width()/720.,height()/950.);
        p.translate(width()/2.,height()/2.);
        p.scale(s,s);
        p.translate(-410,-570);
        const QColor ink("#161f2c"), blue("#2563eb");
        p.drawImage(0,0,map);
        int mode=controller.ctr;
        const QPoint labels[]={{110,766},{335,968},{538,750},{538,489},{386,137},{175,213},{109,537},{109,702}};
        p.setFont(QFont("Sans",12,QFont::Bold));
        for(int i=0;i<8;i++){
            QRectF r(0,0,64,32);
            r.moveCenter(labels[i]);
            p.setPen(Qt::NoPen);
            p.setBrush(mode==i?blue:QColor("#eef2f8"));
            p.drawRoundedRect(r,10,10);
            p.setPen(mode==i?Qt::white:ink);
            p.drawText(r,Qt::AlignCenter,QString("M%1").arg(i));
        }
        p.translate(center); p.rotate(qRadiansToDegrees(angle));
        p.setPen(Qt::NoPen); p.setBrush(ink);
        for(int x:{-32,21}) p.drawRoundedRect(x,-16,11,32,3,3);
        p.setBrush(blue); p.setPen(QPen(Qt::white,2));
        p.drawRoundedRect(-23,-13,46,55,8,8);
        p.setPen(QPen(Qt::white,4));
        p.drawLine(-9,9,0,19); p.drawLine(0,19,9,9);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#64fff1"));
        p.fillRect(QRectF(-28,32,56,8),blue);
        for(int i=0;i<8;i++){
            p.setBrush(ledOn(i)?QColor("#64fff1"):ink);
            p.drawEllipse(QPointF((3.5-i)*pitch,reach),2,2);
        }
    }
};

int main(int argc,char **argv){
    QApplication app(argc,argv);
    QWidget window;
    window.setWindowTitle("Line Tracer | 주행 시뮬레이터");
    window.resize(1080,800);
    window.setMinimumSize(800,620);
    window.setStyleSheet(R"(
        QWidget {background:#edf2f8;color:#142338;font:15px 'Noto Sans CJK KR';}
        QWidget#board, QLabel {background:#142338;color:white;}
        QLabel#title {font-size:26px;font-weight:bold;}
        QLabel#hint {color:#a9bdd6;font-size:13px;}
        QLabel#state {color:#60ead1;font-size:19px;font-weight:bold;}
        QPushButton {background:#293e58;color:white;border:0;border-radius:9px;padding:13px;font-weight:bold;}
        QPushButton:hover {background:#405979;}
        QPushButton#go {background:#2563eb;}
        QPushButton#go:hover {background:#397aff;}
        QPushButton#stop {color:#ffabae;}
        QPushButton:pressed {background:#506580;}
    )");
    auto row=new QHBoxLayout(&window);
    row->setContentsMargins(0,0,0,0); row->setSpacing(0);
    auto board=new QWidget;
    board->setObjectName("board"); board->setFixedWidth(292);
    row->addWidget(board);
    auto panel=new QVBoxLayout(board);
    panel->setContentsMargins(24,28,24,28); panel->setSpacing(12);
    auto label=[&](QString t,QString name="hint"){
        auto l=new QLabel(t); l->setObjectName(name); panel->addWidget(l); return l;
    };
    label("LINE TRACER   /   01");
    label("컨트롤 보드","title");
    panel->addSpacing(4);
    auto state=label("●  출발 대기","state");
    auto info=label("","");
    panel->addStretch();
    auto button=[&](QString t,QString id=""){
        auto b=new QPushButton(t); b->setObjectName(id); panel->addWidget(b); return b;
    };
    auto go=button("출발","go");
    auto step=button("한 구간 이동");
    auto stop=button("정지","stop");
    auto reset=button("처음부터 다시 시작");
    panel->addStretch();
    label("필터 LED   ·   왼쪽 → 오른쪽");
    auto sensors=label("","state");
    auto motors=label("","");
    auto track=new Track;
    row->addWidget(track,1);
    QTimer timer;
    QElapsedTimer clock;
    int origin=0;
    auto refresh=[&]{
        auto &c=track->controller;
        state->setText(track->outside()?"●  맵 이탈":c.ctr==7?"●  완주":!track->ms && !c.ctr?"●  출발 대기":
            !timer.isActive()?"●  일시 정지":c.paused?"●  미션 정지":
            !c.applied_left && !c.applied_right?"●  모터 정지":"●  주행 중");
        info->setText(QString("CTR   %1       %2 s").arg(c.ctr).arg(track->ms/1000.,0,'f',2));
        QString bits;
        for(int i=0;i<8;i++) bits+=track->ledOn(i)?"● ":"○ ";
        sensors->setText(bits);
        motors->setText(QString("PWM    좌 %1    우 %2\n%3    /    %4  px/s")
          .arg(c.applied_left).arg(c.applied_right)
          .arg(track->leftVelocity,0,'f',1).arg(track->rightVelocity,0,'f',1));
        step->setEnabled(c.ctr < FINISH_CTR);
        track->update();
    };
    auto run=[&](){
        if(track->outside() || track->controller.ctr==7) return;
        origin=track->ms; clock.restart(); timer.start(16); refresh();
    };
    QObject::connect(&timer,&QTimer::timeout,[&]{
        auto due=origin+clock.elapsed();
        while(track->ms+5<=due){
            track->tick();
            if(track->outside() || track->controller.ctr==7){
                timer.stop(); break;
            }
        }
        refresh();
    });
    QObject::connect(go,&QPushButton::clicked,[&]{run();});
    QObject::connect(step,&QPushButton::clicked,[&]{timer.stop();track->jumpToNextSection();refresh();});
    QObject::connect(stop,&QPushButton::clicked,[&]{timer.stop();refresh();});
    QObject::connect(reset,&QPushButton::clicked,[&]{track->reset();run();});
    refresh();
    window.show();
    if(app.arguments().contains("--preview")){
        app.processEvents();
        return window.grab().save("/tmp/lt-preview.png")?0:1;
    }
    return app.exec();
}