#!/usr/bin/env python3
"""Rewrite one of this stack's run logs in the inherited stack's logging schema.

Gupta's evaluation is five figures produced by analysis/plot_rover_validation.py from a
single CSV. Converting our log into that schema lets HIS script run unchanged on OUR
runs, so the two systems are compared by identical analysis code rather than by two
different sets of plots. Simulation runs only: it needs the ground truth his logger had.

    usage: gupta_schema.py <run.csv> <out.csv>
"""
import sys
import numpy as np
import pandas as pd

d = pd.read_csv(sys.argv[1]).dropna(subset=['gt_dn'])
t = d['t_sim'].values
dt = np.gradient(t); dt[dt <= 0] = np.nan
e_n, e_e = d['e_n'].values, d['e_e'].values           # body origin -> aim point, NED
out = pd.DataFrame({
    'time': t,
    'drone_x_ned': d['gt_dn'], 'drone_y_ned': d['gt_de'], 'drone_z_ned': d['gt_dd'],
    'drone_vx_ned': d['ekf_vn'], 'drone_vy_ned': d['ekf_ve'],
    'drone_x_enu': d['gt_de'], 'drone_y_enu': d['gt_dn'], 'drone_z_enu': -d['gt_dd'],
    'rover_x_enu': d['gt_ce'], 'rover_y_enu': d['gt_cn'],                   # ENU: x east, y north
    'rover_vx_enu': np.gradient(d['gt_ce'].values) / dt,
    'rover_vy_enu': np.gradient(d['gt_cn'].values) / dt,
    'tag_raw_x_enu': d['gt_ce'], 'tag_raw_y_enu': d['gt_cn'],
    'tag_visible': (d['marker'] != -1).astype(int),
    'kf_tag_x_ned': d['gt_dn'] + e_n, 'kf_tag_y_ned': d['gt_de'] + e_e,     # what the stack believes
    'kf_tag_vx_ned': d['vc_n'], 'kf_tag_vy_ned': d['vc_e'],
    'ema_tag_vx_ned': d['vc_n'], 'ema_tag_vy_ned': d['vc_e'],               # no separate EMA here
    'horizontal_error_m': np.hypot(e_n, e_e),
    'allowed_fov_error_m': np.maximum(0.2, 0.4 * d['alt']),                 # HIS funnel, so the cone matches
    'target_altitude_m': d['alt'],
})
out.to_csv(sys.argv[2], index=False)
print(f'{len(out)} rows -> {sys.argv[2]}')
