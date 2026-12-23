// FR-07 Gazebo live viewer. World coordinates in metres, Z up, +X forward.
#include <QtWidgets>
#include <QOpenGLWidget>
#include <GL/glu.h>
#include <fcntl.h>
#include <unistd.h>
#include <cctype>
#include <cstdio>
#include <cmath>
#include <sstream>

constexpr double deg=180./M_PI;
using V=QVector3D;
static void color(int rgb) {glColor3ub(rgb>>16,(rgb>>8)&255,rgb&255);}
static void point(V p){glVertex3f(p.x(),p.y(),p.z());}
static void box(double x,double y,double z,double a,double b,double c,int rgb){
    glPushMatrix();glTranslated(x,y,z);glScaled(a/2,b/2,c/2);color(rgb);
    glBegin(GL_QUADS);
    for(int k=0;k<3;k++) for(int s:{-1,1}){
        V n; n[k]=s;glNormal3f(n.x(),n.y(),n.z());
        for(int j=0;j<4;j++){
            V p=n;p[(k+1)%3]=(j==1||j==2)?1:-1;p[(k+2)%3]=j>=2?1:-1;point(p);
        }
    }
    glEnd();glPopMatrix();
}
static void drum(double r,double len,int rgb){
    static GLUquadric *q=gluNewQuadric();
    color(rgb);glPushMatrix();glRotated(-90,1,0,0);glTranslated(0,0,-len/2);
    gluCylinder(q,r,r,len,32,1);gluQuadricOrientation(q,GLU_INSIDE);
    gluDisk(q,0,r,32,1);gluQuadricOrientation(q,GLU_OUTSIDE);
    glTranslated(0,0,len);gluDisk(q,0,r,32,1);glPopMatrix();
}
struct Frame {double t=0,x=0,y=0,z=0,h=0,v=0,e=0,phi=0,cmd=0,actual=0,s=0,left=0,right=0;};
class View:public QOpenGLWidget {
    QVector<V> path,trail;
    Frame f;
    QTimer timer;
    QByteArray pending;
    int camera=0;
    double panelScale=1.,az=-.55,el=.48,zoom=1,peak=0,total=0;
    QPoint drag;
    bool ended=false,saved=false;
    QString label;
    bool manual() const {return label=="Keyboard";}
    // Only the keyboard simulator connects the viewer's stdout to a key reader.
    void keyEvent(QKeyEvent* e, bool pressed){
        if(!manual() || e->isAutoRepeat())return;
        char key;
        switch(e->key()){
            case Qt::Key_Up: case Qt::Key_W: key='w';break;
            case Qt::Key_Down: case Qt::Key_S: key='s';break;
            case Qt::Key_Left: case Qt::Key_A: key='a';break;
            case Qt::Key_Right: case Qt::Key_D: key='d';break;
            case Qt::Key_Space:
                if(pressed){putchar(' ');fflush(stdout);}
                return;
            case Qt::Key_Q: if(pressed)close();return;
            default:return;
        }
        putchar(pressed ? key : std::toupper(key));
        fflush(stdout);
    }
public:
    View(QString name):label(name){
        setWindowTitle("FR-07 Pro  •  Gazebo Fortress");resize(1160,750);
        setMinimumSize(800,550);
        fcntl(0,F_SETFL,fcntl(0,F_GETFL)|O_NONBLOCK);
        connect(&timer,&QTimer::timeout,this,[this](){readFrames();});
        timer.start(16);
    }
    void readFrames(){
        char data[16384];ssize_t n;
        while((n=read(0,data,sizeof data))>0)pending.append(data,n);
        int i;
        while((i=pending.indexOf('\n'))>=0){
            std::istringstream in(pending.left(i).toStdString());pending.remove(0,i+1);
            char kind;in>>kind;
            if(kind=='P'){double x,y;in>>x>>y;path.append(V(x,y,0));}
            if(kind=='L')in>>total;
            if(kind=='F' && in>>f.t>>f.x>>f.y>>f.z>>f.h>>f.v>>f.e>>f.phi>>f.cmd>>f.actual>>f.s>>f.left>>f.right){
                V pt(f.x,f.y,.021);
                if(!manual() || trail.empty() || (trail.last()-pt).length()>.01)
                    trail.append(pt);
                peak=std::max(peak,std::abs(f.e));
            }
        }
        if(n==0){ended=true;timer.stop();}
        update();
        if(!saved && f.t>=5 && qEnvironmentVariableIsSet("FR07_SCREENSHOT")){
            saved=true; grabFramebuffer().save(qEnvironmentVariable("FR07_SCREENSHOT"));
        }
        if(ended && (manual() || qEnvironmentVariableIsSet("FR07_AUTOCLOSE")))close();
    }
    void mousePressEvent(QMouseEvent* e)override {drag=e->pos();}
    void mouseMoveEvent(QMouseEvent* e)override {
        QPoint d=e->pos()-drag;drag=e->pos();az-=d.x()*.008;
        el=std::clamp(el+d.y()*.006,.11,1.55);update();
    }
    void wheelEvent(QWheelEvent* e)override {
        zoom=std::clamp(zoom*std::exp(-.001*e->angleDelta().y()),.45,3.5);update();
    }
    void changeEvent(QEvent* e)override {
        if(manual() && e->type()==QEvent::ActivationChange && !isActiveWindow()){
            putchar(' ');fflush(stdout);
        }
        QOpenGLWidget::changeEvent(e);
    }
    void keyReleaseEvent(QKeyEvent* e)override {keyEvent(e,false);}
    void keyPressEvent(QKeyEvent* e)override {
        keyEvent(e,true);
        if(e->key()==Qt::Key_Plus || e->key()==Qt::Key_Equal || e->key()==Qt::Key_Minus){
            panelScale=std::clamp(panelScale+(e->key()==Qt::Key_Minus?-.1:.1),.7,1.7);
            update();return;
        }
        if(e->key()==Qt::Key_Escape){close();return;}
        if(e->key()>=Qt::Key_1 && e->key()<=Qt::Key_3){
            camera=e->key()-Qt::Key_1;zoom=1;
            el=camera==1?1.42:camera==2?.29:.48;
            az=camera==1?-.75:camera==2?-1.3:-.55;
            update();
        }
    }
    void initializeGL()override {
        glEnable(GL_DEPTH_TEST);glEnable(GL_NORMALIZE);glEnable(GL_COLOR_MATERIAL);
        glEnable(GL_LIGHT0);glLightModeli(GL_LIGHT_MODEL_TWO_SIDE,GL_FALSE);
        GLfloat ambient[]={.52,.55,.58,1};glLightModelfv(GL_LIGHT_MODEL_AMBIENT,ambient);
        glClearColor(.69,.80,.86,1);
    }
    void vehicle(){
        glPushMatrix();glTranslated(f.x,f.y,f.z);glRotated(f.h*deg,0,0,1);
        box(.33,0,.011,1.42,.84,.002,0x1e3036);
        glEnable(GL_LIGHTING);
        box(.33,0,.30,1.30,.48,.13,0x243746);
        box(.33,0,.414,1.32,.525,.15,0x119994);
        box(.33,0,.49,1.14,.465,.014,0xd4ebe7);
        box(.10,0,.50,.46,.37,.022,0x334957);
        for(int s:{-1,1}){
            box(.994,.173*s,.44,.018,.13,.056,0xffefb8);
            box(-.334,.17*s,.44,.018,.128,.052,0xff5035);
            box(.33,.27*s,.36,.30,.055,.07,0x293645);
        }
        box(.78,0,.504,.042,.45,.008,0xffa42b);
        for(int s:{-1,1})for(int front:{0,1}){
            glPushMatrix();glTranslated(front*.66,s*.3225,.21);
            if(front)glRotated(deg*(s>0?f.left:f.right),0,0,1);
            glRotated(f.s/.21*deg,0,1,0);
            drum(.21,.12,0x151c22);drum(.126,.127,0x88989f);drum(.093,.13,0x33434e);
            drum(.039,.14,0xffa42b);
            for(int i=0;i<24;i++){glRotated(15,0,1,0);box(0,0,.207,.023,.114,.009,0x24303a);}
            glPopMatrix();
        }
        glDisable(GL_LIGHTING);glPopMatrix();
    }
    void ribbon(const QVector<V>& pts,float w,float z,int rgb){
        if(pts.size()<2)return;
        color(rgb);glBegin(GL_TRIANGLE_STRIP);
        for(int i=0;i<pts.size();i++){
            V d=pts[qMin(i+1,pts.size()-1)]-pts[qMax(i-1,0)];
            V n=V(-d.y(),d.x(),0).normalized()*w;
            point(pts[i]+n+V(0,0,z));point(pts[i]-n+V(0,0,z));
        }
        glEnd();
    }
    void paintGL()override {
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);glEnable(GL_DEPTH_TEST);
        glMatrixMode(GL_PROJECTION);glLoadIdentity();gluPerspective(48.,double(width())/height(),.04,260.);
        glMatrixMode(GL_MODELVIEW);glLoadIdentity();
        double dir=camera==1?az:az+f.h;
        double dist=(camera==1?53:camera==2?3.35:5.15)*zoom;
        double ahead=camera==0?1.03:.33;
        double x=camera==1?0:f.x+ahead*cos(f.h),y=camera==1?0:f.y+ahead*sin(f.h);
        gluLookAt(x-dist*cos(dir)*cos(el),y-dist*sin(dir)*cos(el),.24+dist*sin(el),x,y,.24,0,0,1);
        GLfloat sun[]={.4f,-.3f,.9f,0};glLightfv(GL_LIGHT0,GL_POSITION,sun);
        glDisable(GL_LIGHTING);
        box(0,0,-.06,260,260,.1,0x819e8f);
        color(0x90ab9a);glBegin(GL_LINES);
        for(int i=-48;i<=48;i+=2){
            glVertex3f(i,-48,0);glVertex3f(i,48,0);glVertex3f(-48,i,0);glVertex3f(48,i,0);
        }glEnd();
        ribbon(path,1.40,.002,0xbfcac3);ribbon(path,1.34,.004,0x445460);
        ribbon(path,1.20,.006,0xe7e7d7);ribbon(path,1.17,.008,0x374955);
        ribbon(path,.055,.013,0xffb74d);
        ribbon(trail,.026,.001,0x4aefcb);
        vehicle();
        glDisable(GL_DEPTH_TEST);
        QPainter p(this);p.setRenderHint(QPainter::Antialiasing);
        auto panel=[&](int x,int y,int w,int h){
            p.setBrush(QColor(9,25,35,232));p.setPen(Qt::NoPen);p.drawRoundedRect(x,y,w,h,12,12);
        };
        auto text=[&](int x,int y,QString s,int size=14,QString color="#f0f6fa"){
            QFont font("Noto Sans CJK SC");font.setPixelSize(size);p.setFont(font);p.setPen(QColor(color));p.drawText(x,y,s);
        };
        auto num=[](double v,int d=2){return QString::number(v,'f',d);};
        p.save();
        p.translate(18,18);
        double autoScale=std::clamp(std::min(width()/1450.,height()/900.),1.,1.95);
        double scale=std::min({panelScale*autoScale,(width()-250)/404.,(height()-120)/310.});
        p.scale(scale,scale);
        panel(0,0,404,310);
        text(22,39,"FR-07 PRO    /    "+label,23,"#64e5ce");
        text(20,92,num(f.v)+" m/s",38);text(243,89,num(f.t)+" s",29);
        p.setPen(QPen(QColor("#425766"),1));p.drawLine(22,111,382,111);
        auto reading=[&](int y,QString name,QString value,QString col){
            text(22,y,name,22,"#c6d9e1");
            text(213,y,value,26,col);
        };
        if(manual()){
            reading(151,"后轴 X",num(f.x)+" m","#64e5ce");
            reading(195,"后轴 Y",num(f.y)+" m","#ffffff");
        }else{
            reading(151,"横向误差",num(f.e*100)+" cm","#64e5ce");
            reading(195,"峰值误差",num(peak*100)+" cm",peak>.2?"#ff796c":"#ffffff");
        }
        reading(239,"指令转角",num(f.cmd*deg)+"°","#ffbd62");
        reading(283,"实际转角",num(f.actual*deg)+"°","#ffffff");
        p.restore();
        p.save();p.translate(width()-18,18);p.scale(autoScale,autoScale);
        int right=-188;p.translate(0,-18);panel(right,18,188,214);
        text(right+15,45,ended?"数据流结束":"GAZEBO   /   LIVE",14,"#64e5ce");
        auto toMap=[&](V pt){return QPointF(right+94+pt.x()*5,135-pt.y()*5);};
        for(auto points:{&path,&trail}){
            QPolygonF line; for(auto pt:*points)line<<toMap(pt);
            p.setPen(QPen(QColor(points==&path?"#ffbd62":"#4aefcb"),2));p.drawPolyline(line);
        }
        p.setBrush(Qt::white);p.setPen(Qt::NoPen);p.drawEllipse(toMap(V(f.x,f.y,0)),4,4);
        p.restore();
        int bottom=height()-78;panel(18,bottom,width()-36,60);
        if(manual()){
            text(36,bottom+36,"WASD / 方向键    松开归零    空格停车    1 / 2 / 3 切换视角    Q 退出",16,"#64e5ce");
            return;
        }
        text(36,bottom+26,"1 跟车    2 全场    3 侧视    拖动旋转    滚轮缩放    + / − 仪表    Esc 关闭");
        text(width()-195,bottom+26,num(f.s,1)+" / "+num(total,1)+" m",15,"#64e5ce");
        p.setPen(QPen(QColor("#425766"),4));p.drawLine(36,bottom+44,width()-36,bottom+44);
        p.setPen(QPen(QColor("#5be5cc"),4));p.drawLine(36,bottom+44,36+(width()-72)*f.s/std::max(1.,total),bottom+44);
    }
};
int main(int argc,char**argv){
    QApplication app(argc,argv);
    QSurfaceFormat format;format.setDepthBufferSize(24);format.setSamples(4);format.setVersion(2,1);
    QSurfaceFormat::setDefaultFormat(format);
    View view(argc>1?QString::fromUtf8(argv[1]):"Preview");view.showMaximized();return app.exec();
}
