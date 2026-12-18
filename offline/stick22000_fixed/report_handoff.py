import csv,sys,math
failed=False
for mode in ('fixed','settled'):
 with open(mode+'.csv') as f:rows=list(csv.DictReader(f))
 if len(rows)!=44 or len({tuple(r[k] for k in ('case','roll_kd','pitch_kd','pd_ticks','lag_ticks','onset')) for r in rows})!=44:
  sys.exit('Incomplete audit: '+mode)
 good=[]
 for r in rows:
  if (r['result']=='pass' and r['mode']==mode and r['audit_phase']=='ready_stopped'
      and float(r['fixed_s'])==5 and float(r['completed_s'])==37 and int(r['error'])==0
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
sys.exit(int(failed))
