"""Parse the diagnostic strace network payloads; no robot connection."""
import re,struct,json,sys
from pathlib import Path
for file in sys.argv[1:]:
 pending={}; udp=[]; sends=[]; replies=[]
 for line in Path(file).read_text().splitlines():
  match=re.match(r'(\d+)\s+([\d.]+)\s+(.*)',line)
  if not match:continue
  pid,stamp,body=match.groups();t=float(stamp)
  if '<unfinished ...>' in body:
   pending[pid]=(t,body.replace('<unfinished ...>',''));continue
  if body.startswith('<...'):
   if pid not in pending:continue
   start,prefix=pending.pop(pid)
   body=prefix+re.sub(r'^<\.\.\. \w+ resumed>','',body)
   end=t
  else:
   start=t
   dur=re.search(r'<([\d.]+)>$',body)
   end=t+(float(dur[1]) if dur else 0)
  payload=re.search(r'"((?:\\x[0-9a-f]{2})+)"',body)
  if not payload:continue
  data=bytes.fromhex(payload[1].replace('\\x',''))
  if body.startswith('sendto(3,') and len(data)==26 and data[:2]==b'\x03\x00':
   sends.append((start,end))
  if body.startswith('recvfrom(4,') and len(data)==23:
   seq,width=struct.unpack_from('<Id',data)
   udp.append((end,seq,width))
  if body.startswith('recvfrom(3,'):
   replies.append((end,len(data)))
 if not sends or not udp:raise RuntimeError(file)
 begin,send_end=sends[0];initial=next(x[2] for x in reversed(udp) if x[0]<begin)
 after=[x for x in udp if x[0]>=begin]
 onset=next(x for x in after if abs(x[2]-initial)>=.0005)
 unchanged=[x for x in after if x[0]<onset[0]]
 summary=dict(trace=file,send_syscall_ms=(send_end-begin)*1000,
   first_changed_udp_ms=(onset[0]-begin)*1000,
   last_pre_threshold_udp_ms=(unchanged[-1][0]-begin)*1000 if unchanged else None,
   pre_threshold_packet_count=len(unchanged),
   pre_threshold_width_range_mm=[min(x[2] for x in unchanged)*1000,max(x[2] for x in unchanged)*1000],
   udp_packets=len(after),udp_sequence_gaps=sum(max(0,b[1]-a[1]-1) for a,b in zip(after,after[1:])),
   max_udp_receive_gap_ms=max((b[0]-a[0])*1000 for a,b in zip(after,after[1:])),
   tcp_response_ms=[(t-begin)*1000 for t,n in replies if t>begin])
 Path(file+'.summary.json').write_text(json.dumps(summary,indent=2))
 print(json.dumps(summary,indent=2))
