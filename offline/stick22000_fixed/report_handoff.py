import csv,sys,math
failed=False
for mode in ('fixed','settled'):
 with open(mode+'.csv') as f:rows=list(csv.DictReader(f))
 if len(rows)!=44 or len({tuple(r[k] for k in ('case','roll_kd','pitch_kd','pd_ticks','lag_ticks','onset')) for r in rows})!=44:
  sys.exit('Incomplete audit: '+mode)
 good=[]
 for r in rows:
  if (r['result']==r['audit_result']=='pass' and r['audit_case']==r['case'] and r['mode']==mode and r['audit_phase']=='ready_stopped'
      and float(r['fixed_s'])==5 and float(r['completed_s'])==37 and int(r['error'])==int(r['audit_error'])==0 and float(r['audit_duration_s'])==37
      and all(math.isfinite(float(v)) for k,v in r.items() if k not in ('mode','case','result','audit_case','audit_result','audit_phase'))
      and float(r['fixed_waist_nm'])<30 and float(r['audit_waist_motor_nm'])<30
      and float(r['audit_motor_cap_samples'])==0 and float(r['audit_direct_hits'])==0):
   good.append(r)
  else:print('FAIL',mode,r['case'],r['pd_ticks'],r['result'])
 print(mode,len(good),'/ 44')
 failed |= len(good)!=44
 if good:
  for key in ['fixed_waist_nm','audit_waist_motor_nm','tilt2_deg','drift2_cm','audit_ankle_cap_samples','audit_fk_error_rad']:
   print(key,max(float(r[key]) for r in good))
with open('release.csv') as f:
 rows=list(csv.DictReader(f))
expected={(case,seam) for case in ('fixed','pitch-4','pitch+4') for seam in (423,443,454,471,499,515)}
if len(rows)!=18 or {(r['case'],int(r['seam'])) for r in rows}!=expected:
 sys.exit('Incomplete release audit')
good=[]
for r in rows:
 seam=int(r['seam'])
 if (r['result']=='pass' and int(r['prior_frame'])==(seam+246 if seam+246<727 else seam)
     and all(math.isfinite(float(v)) for k,v in r.items() if k not in ('result','case'))
     and 0<float(r['stop1_s'])<6 and 0<float(r['stop2_s'])<6
     and float(r['walk_m'])>.5 and float(r['restart_m'])>.3 and 0<=float(r['waist_nm'])<30):
  good.append(r)
 else:print('FAIL release',r['case'],seam)
print('release',len(good),'/ 18')
failed |= len(good)!=18
for key in ('stop1_s','distance1_m','stop2_s','distance2_m'):
 if good:print(key, max(float(r[key]) for r in good))
sys.exit(int(failed))
