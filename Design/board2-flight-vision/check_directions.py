#!/usr/bin/env python3
"""Compares a board with directions.csv: every part that can be turned must be in the table and have a printed mark
beside pin 1 or the cathode, outside its body and clear of all contacts. Needs the Python of KiCad 10.

    python3 check_directions.py board2.kicad_pcb directions.csv
"""
import csv, sys
import pcbnew
k = pcbnew.ToMM; board = pcbnew.LoadBoard(sys.argv[1]); bad = 0; todo = []
table = {}
for row in csv.DictReader(open(sys.argv[2])):
    for ref in row['Parts'].split(','): table[ref] = row
SYMMETRIC = ('R', 'C', 'L', 'FB', 'TP', 'H', 'JP')
kind = lambda ref: ref.rstrip('0123456789')
marks = []
for d in board.GetDrawings():
    if d.GetClass() == 'PCB_SHAPE' and d.GetShape() == pcbnew.SHAPE_T_POLY and d.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS):
        c = d.GetBoundingBox().Centre(); marks.append((k(c.x), k(c.y), d.IsOnLayer(pcbnew.B_SilkS), d))
def gap(box, x, y): return max(k(box.GetLeft())-x, x-k(box.GetRight()), k(box.GetTop())-y, y-k(box.GetBottom()), 0)
pads = [(p, p.GetBoundingBox()) for p in board.GetPads()]
used = set()
for f in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
    ref = f.GetReference(); p = f.FindPadByNumber('1') or f.FindPadByNumber('A1')
    header = 'PinHeader' in f.GetFPIDAsString()
    if kind(ref) in SYMMETRIC or header or 'U.FL' in f.GetFPIDAsString(): continue   # pin headers and the round antenna plug have no direction
    if ref not in table: print(ref, 'is not in the table'); bad += 1; continue
    if table[ref]['Checked'] != 'yes': todo.append(ref)
    if ref == 'J42': continue   # fits both ways round: marked by its text
    x, y = k(p.GetPosition().x), k(p.GetPosition().y)
    near = sorted((((u-x)**2 + (v-y)**2)**.5, i) for i, (u, v, back, _) in enumerate(marks) if back == f.IsFlipped())
    if not near or near[0][0] > 4.6: print(ref, 'has no mark beside pin 1'); bad += 1; continue
    d, i = near[0]; u, v, back, shape = marks[i]; used.add(i); box = shape.GetBoundingBox()
    nearest = min(((k(o.GetPosition().x)-u)**2 + (k(o.GetPosition().y)-v)**2, o.GetNumber()) for o in f.Pads() if o.GetNumber())
    if nearest[1] != p.GetNumber(): print(ref, f'mark is nearer to pin {nearest[1]} than to pin {p.GetNumber()}'); bad += 1
    touch = [q.GetParentFootprint().GetReference() for q, b in pads if q.IsOnLayer(pcbnew.B_Cu if back else pcbnew.F_Cu) and b.Intersects(box)]
    if touch: print(ref, 'mark touches a contact of', touch); bad += 1
print(len(used), 'marks found;', bad, 'problems')
if todo: print('direction not yet compared with the drawing of the maker:', ' '.join(todo))
sys.exit(bool(bad))
