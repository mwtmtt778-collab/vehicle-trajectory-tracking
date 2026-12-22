"""Reconstruct Fig. 3 and Fig. 2 gain curves from the 2020 paper."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from tracking_control.preview_controller import Preview, MKZ, MKZ_Q

def step_response(seconds):
    c = Preview(MKZ,15,MKZ_Q,seconds or 0.)
    t = np.arange(151)*MKZ.dt
    road = np.where(np.arange(len(t)+len(c.kd))>=60,.01,0.)
    x = np.zeros(4)
    rows = []
    for i,now in enumerate(t):
        fb,ff = c.parts(x,road[i:i+len(c.kd)])
        if seconds is None:
            ff = 0.
        delta = np.clip(fb+ff,-np.deg2rad(25),np.deg2rad(25))
        rows.append([now,road[i],*x,delta,fb,ff])
        x = c.A@x+c.B*delta+c.D*road[i]
    return np.array(rows)

if __name__ == '__main__':
    root = Path.cwd() / "results" / "simulation"
    root.mkdir(parents=True, exist_ok=True)
    fig,axes = plt.subplots(3,2,figsize=(11,8),sharex=True,layout='constrained')
    fig.suptitle('Xu & Peng (2020)    /    Fig. 3 reconstruction     •     MKZ   15 m/s   ·   R = 100 m')
    for seconds,color,style in [(None,'#2166ac','-'),(.4,'#159572','-'),(6,'#393849','--'),(2,'#da501e','-')]:
        rows = step_response(seconds)
        label = 'Feedback only' if seconds is None else f'{seconds} s'
        print(label, 'final lateral error (cm)', rows[-1,2]*100)
        np.savetxt(root/f'mkz_{seconds}.csv',rows,delimiter=',',header='t,kappa,e_y,de_y,e_phi,de_phi,delta,feedback,feedforward',comments='')
        for ax,col,unit,ylabel in zip(axes.flat,[1,6,2,3,4,5],[1,180/np.pi,100,100,100,100],
                                     ['Curvature (1/m)','Steering (deg)','Lateral (cm)','Lateral rate (cm/s)','Heading (0.01 rad)','Heading rate (0.01 rad/s)']):
            if col != 1 or seconds is None:
                ax.plot(rows[:,0],rows[:,col]*unit,style,color=color,label=label,lw=1.6)
            ax.set_ylabel(ylabel)
    for ax in axes.flat:
        ax.axvline(2.4,c='gray',ls=':',lw=1)
        ax.grid(alpha=.2)
        ax.set_xlim(0,6)
    axes[0,1].legend(fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel('Time (s)')
    fig.savefig(root/'mkz_step.png',dpi=150)
    fig,ax=plt.subplots(figsize=(8,3.8),layout='constrained')
    for speed in [5,10,15,20,25]:
        c = Preview(MKZ,speed,MKZ_Q,6.)
        ax.plot(np.arange(len(c.kd))*MKZ.dt,-c.kd,label=f'{speed} m/s')
    ax.set(xlabel='Preview time (s)',ylabel='Applied gain -Kf (m)',title='MKZ   /   Curvature feedforward at fixed Q and R')
    ax.legend()
    ax.grid(alpha=.25)
    fig.savefig(root/'mkz_gains.png',dpi=150)

def frequency(root):
    """Eq. 43, preview uses future samples, hence positive powers of z."""
    w=np.geomspace(.1,np.pi/MKZ.dt,450)
    z=np.exp(1j*w*MKZ.dt)
    fig,axs=plt.subplots(2,2,figsize=(10,6),sharex=True,layout='constrained')
    for horizon in [None,.4,2,6]:
        c=Preview(MKZ,15,MKZ_Q,horizon or 0.)
        values=[]
        for zi in z:
            gain=np.polynomial.polynomial.polyval(zi,c.kd) if horizon else 0.
            values.append(np.linalg.solve(zi*np.eye(4)-c.closed,c.D-c.B*gain))
        db=20*np.log10(np.maximum(np.abs(values),1e-14))
        for ax,y,name in zip(axs.flat,db.T,['Lateral','Lateral rate','Heading','Heading rate']):
            ax.semilogx(w,y,label=f'{horizon} s' if horizon else 'Feedback only')
            ax.grid(alpha=.22,which='both')
            ax.set_ylabel(name+' (dB)')
    axs[0,0].legend()
    for ax in axs[-1]:
        ax.set_xlabel('Frequency (rad/s)')
    fig.suptitle('MKZ   /   Curvature to tracking error    •    15 m/s')
    fig.savefig(root/'mkz_frequency.png',dpi=150)


def finite_gain(c,n,weights):
    """Condensed finite horizon cost, Eq. 46. Validate inactive bounds below."""
    # Stack x[0] through x[n]. The final input has no effect on this state stack.
    X=np.vstack([np.linalg.matrix_power(c.A,i) for i in range(n+1)])
    G=np.zeros((4*(n+1),n))
    H=np.zeros_like(G)
    for i in range(n):
        G[4*(i+1):,i]=X[:4*(n-i)]@c.B
        H[4*(i+1):,i]=X[:4*(n-i)]@c.D
    W=G.T*np.tile(weights,n+1)
    return np.linalg.solve(np.eye(n)+W@G,W@np.hstack((X,H)))


def mixed(root):
    # Approximate input read from Fig. 5. The speed and cost are assumptions.
    t=np.arange(601)*MKZ.dt
    tt=np.arange(652)*MKZ.dt
    road=np.where((tt>=2)&(tt<6),.02,0.)
    road[tt>=9]=.05*np.sin(np.pi*(tt[tt>=9]-9)/4)
    fig,axes=plt.subplots(5,1,figsize=(10,9),sharex=True,layout='constrained')
    axes[0].plot(t,road[:len(t)],color='#334957')
    axes[0].set_ylabel('Curvature (1/m)')
    for horizon in [.4,2]:
        weights=(.77,.0001,5.15,.0235)  # fit to Fig. 5 lateral amplitudes
        c=Preview(MKZ,10,weights,horizon)
        n=len(c.kd)-1
        gain=finite_gain(c,n,weights)
        for mode in ['Preview','MPC']:
            x=np.zeros(4)
            rows=[]
            for i,now in enumerate(t):
                if mode=='Preview':
                    u=sum(c.parts(x,road[i:i+n+1]))
                else:
                    seq=-gain@np.r_[x,road[i:i+n]]
                    assert abs(seq).max()<np.deg2rad(25)
                    u=seq[0]
                assert abs(u)<np.deg2rad(25)
                rows.append([now,road[i],*x,u])
                x=c.A@x+c.B*u+c.D*road[i]
            rows=np.array(rows)
            print(mode,horizon,'RMS cm',np.sqrt(np.mean(rows[:,2]**2))*100)
            np.savetxt(root/f'mixed_{mode}_{horizon}.csv',rows,delimiter=',',comments='',
                       header='t,kappa,e_y,de_y,e_phi,de_phi,delta')
            for ax,col,scale,unit in zip(axes[1:],[6,2,3,4],[180/np.pi,100,100,100],
                    ['Steer (deg)','Lateral (cm)','Rate (cm/s)','Yaw (0.01 rad)']):
                ax.plot(t,rows[:,col]*scale,'--' if mode=='MPC' else '-',label=f'{mode} {horizon} s')
                ax.set_ylabel(unit)
    axes[1].legend(ncol=4,fontsize=8)
    for ax in axes:
        ax.grid(alpha=.2)
    axes[-1].set_xlabel('Time (s)')
    fig.suptitle('MKZ   /   Fig. 5 scenario approximation    •    assumed 10 m/s')
    fig.savefig(root/'mkz_mixed.png',dpi=150)


if __name__=='__main__':
    frequency(root)
    mixed(root)
