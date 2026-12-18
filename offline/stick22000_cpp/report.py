import csv,sys
rows=list(csv.DictReader(open(sys.argv[1])))
assert len(rows)==44 and len({(r['case'],r['roll_kd'],r['pd_ms'],r['sensor_ms'],r['target_ms'],r['onset_s']) for r in rows})==44
bad=[r for r in rows if r['result']!='pass' or float(r['duration_s'])<37 or int(r['error'])]
print('通过',44-len(bad),'/44，最后一项为高阻尼并启用速度滤波')
for r in bad: print(*(r[k] for k in ['case','roll_kd','pd_ms','sensor_ms','target_ms','onset_s','duration_s','result']))
sys.exit(bool(bad))
