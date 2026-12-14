import numpy as np
import matplotlib.pyplot as plt
import matplotlib as mpl

def plot_errors(GT, PFwinter, PFsummer, dt=0.1):
    """
    Plot the position and velocity errors for PFwinter and PFsummer with respect to GT
    in two separate figures. A green dashed reference line is now drawn only between
    the first and last time points, with circle markers at each end.
    """
    # Extract position (0,1) and velocity (3,4)
    GT_pos, PFw_pos, PFs_pos = GT[:, [0,1]], PFwinter[:, [0,1]], PFsummer[:, [0,1]]
    GT_vel, PFw_vel, PFs_vel = GT[:, [3,4]], PFwinter[:, [3,4]], PFsummer[:, [3,4]]
    
    # Errors
    err_w_pos = PFw_pos - GT_pos;   err_s_pos = PFs_pos - GT_pos
    err_w_vel = PFw_vel - GT_vel;   err_s_vel = PFs_vel - GT_vel
    
    # Time vector
    time = np.arange(GT.shape[0]) * dt
    t_start, t_end = time[0], time[-1]
    
    # Plot settings
    lw, fs, fslx, fsly, ts = 4, 15, 12, 12, 12
    legend_props = {'weight':'bold','size':ts}
    
    # --- Position Errors ---
    fig1, axs1 = plt.subplots(2,1,figsize=(7,8))
    pos_titles = ['Position Error - North','Position Error - East']
    for i, ax in enumerate(axs1):
        ax.plot(time, err_w_pos[:,i], label='Raw Images', linewidth=lw)
        ax.plot(time, err_s_pos[:,i], label='Domain Adapted Images', linewidth=lw)
        # finite zero line
        ax.plot([t_start, t_end], [0,0], linestyle='--', color='green', linewidth=2)
        
        ax.set_title(pos_titles[i], fontweight='bold', fontsize=fs)
        ax.set_xlabel('Time', fontsize=fslx, fontweight='bold')
        ax.set_ylabel('Error [m]', fontsize=fsly)
        ax.legend(loc='upper left', prop=legend_props, framealpha=1)
        ax.grid(True)
        ax.tick_params(labelsize=ts)
        plt.setp(ax.get_xticklabels(), fontweight='bold')
        plt.setp(ax.get_yticklabels(), fontweight='bold')
    
    fig1.tight_layout()
    fig1.align_ylabels(axs1)
    
    # --- Velocity Errors ---
    fig2, axs2 = plt.subplots(2,1,figsize=(7,8))
    vel_titles = ['Velocity Error - North','Velocity Error - East']
    for i, ax in enumerate(axs2):
        ax.plot(time, err_w_vel[:,i], label='Raw Images', linewidth=lw)
        ax.plot(time, err_s_vel[:,i], label='Domain Adapted Images', linewidth=lw)
        # finite zero line
        ax.plot([t_start, t_end], [0,0], linestyle='--', color='green', linewidth=2)

        
        ax.set_title(vel_titles[i], fontweight='bold', fontsize=fs)
        ax.set_xlabel('Time', fontsize=fslx, fontweight='bold')
        ax.set_ylabel('Error [m/s]', fontsize=fsly)
        ax.legend(loc='upper left', prop=legend_props, framealpha=1)
        ax.grid(True)
        ax.tick_params(labelsize=ts)
        plt.setp(ax.get_xticklabels(), fontweight='bold')
        plt.setp(ax.get_yticklabels(), fontweight='bold')
    
    fig2.tight_layout()
    fig2.align_ylabels(axs2)
    
    plt.show()


def plot_horizontal_errors(GT, PFwinter, PFsummer, dt=0.1):
    """
    Plot horizontal position and velocity errors in two separate figures.
    Horizontal error is computed as:
        H = sqrt((ΔN)^2 + (ΔE)^2)
    where Δ = PF − GT.
    Each figure has a green dashed zero‐error line (finite, with end markers)
    spanning exactly the time range of GT.
    """
    # --- extract N, E position and velocity ---
    GT_pos = GT[:, [0, 1]]
    PFw_pos = PFwinter[:, [0, 1]]
    PFs_pos = PFsummer[:, [0, 1]]
    
    GT_vel = GT[:, [3, 4]]
    PFw_vel = PFwinter[:, [3, 4]]
    PFs_vel = PFsummer[:, [3, 4]]
    
    # --- compute errors ---
    err_w_pos = PFw_pos - GT_pos
    err_s_pos = PFs_pos - GT_pos
    err_w_vel = PFw_vel - GT_vel
    err_s_vel = PFs_vel - GT_vel
    
    # --- horizontal errors ---
    Hpos_w = np.sqrt(err_w_pos[:,0]**2 + err_w_pos[:,1]**2)
    Hpos_s = np.sqrt(err_s_pos[:,0]**2 + err_s_pos[:,1]**2)
    Hvel_w = np.sqrt(err_w_vel[:,0]**2 + err_w_vel[:,1]**2)
    Hvel_s = np.sqrt(err_s_vel[:,0]**2 + err_s_vel[:,1]**2)
    
    # --- time vector ---
    time = np.arange(GT.shape[0]) * dt
    t0, t1 = time[0], time[-1]
    
    # --- common styling ---
    lw = 4
    ms = 8
    legend_props = {'weight':'bold','size':12}
    
    # --- Figure 1: Horizontal Position Error ---
    fig1, ax1 = plt.subplots(figsize=(8, 4))
    ax1.plot(time, Hpos_w, label='Raw Images', linewidth=lw)
    ax1.plot(time, Hpos_s, label='Domain Adapted Images',         linewidth=lw)
    # finite zero‐error line + markers
    ax1.plot([t0, t1], [0, 0],       linestyle='--', color='green', linewidth=2)
    ax1.set_title('Horizontal Position Error', fontweight='bold', fontsize=15)
    ax1.set_xlabel('Time [s]',              fontsize=12, fontweight='bold')
    ax1.set_ylabel('Error [m]',             fontsize=12, fontweight='bold')
    ax1.legend(loc='best', prop=legend_props, framealpha=1)
    ax1.grid(True)
    ax1.tick_params(axis='both', which='major', labelsize=12)
    plt.setp(ax1.get_xticklabels(), fontweight='bold')
    plt.setp(ax1.get_yticklabels(), fontweight='bold')
    fig1.tight_layout()
    
    # --- Figure 2: Horizontal Velocity Error ---
    fig2, ax2 = plt.subplots(figsize=(8, 4))
    ax2.plot(time, Hvel_w, label='Raw Images', linewidth=lw)
    ax2.plot(time, Hvel_s, label='Domain Adapted Images',         linewidth=lw)
    ax2.plot([t0, t1], [0, 0],       linestyle='--', color='green', linewidth=2)
    ax2.set_title('Horizontal Velocity Error', fontweight='bold', fontsize=15)
    ax2.set_xlabel('Time [s]',               fontsize=12, fontweight='bold')
    ax2.set_ylabel('Error [m/s]',            fontsize=12, fontweight='bold')
    ax2.legend(loc='best', prop=legend_props, framealpha=1)
    ax2.grid(True)
    ax2.tick_params(axis='both', which='major', labelsize=12)
    plt.setp(ax2.get_xticklabels(), fontweight='bold')
    plt.setp(ax2.get_yticklabels(), fontweight='bold')
    fig2.tight_layout()
    
    plt.show()




GT       = np.load('data_GT_2505.npy')  # shape: (num_frames, 256, 256, 3)
PFwinter = np.load('data_EST_2505_gan.npy')  # shape: (num_frames, 256, 256, 3)
PFsummer = np.load('data_EST_2505_nogan.npy')  # shape: (num_frames, 256, 256, 3)

cut = -1
print(PFsummer)
print(PFwinter)
plot_horizontal_errors(GT[0:cut,:], PFwinter[0:cut,:], PFsummer[0:cut,:])