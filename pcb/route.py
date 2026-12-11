"""Autoroute carrier.kicad_pcb with Freerouting, then pour ground on both
layers. Run with KiCad's python (build.ps1 does):
    <KiCad>/bin/python.exe route.py
Leaves the routed board in carrier.kicad_pcb (the unrouted one is kept as
carrier_unrouted.kicad_pcb).
"""
import os
import shutil
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, 'carrier.kicad_pcb')
DSN = os.path.join(HERE, 'carrier.dsn')
SES = os.path.join(HERE, 'carrier.ses')
# 1.9: version 2.1 ignores every pass and time limit and never stops
JAR = os.path.join(HERE, 'tools', 'freerouting-1.9.0.jar')
MM = pcbnew.FromMM


def route():
    shutil.copy(PCB, os.path.join(HERE, 'carrier_unrouted.kicad_pcb'))
    board = pcbnew.LoadBoard(PCB)
    if not pcbnew.ExportSpecctraDSN(board, DSN):
        sys.exit('DSN export failed')
    if os.path.exists(SES):
        os.remove(SES)
    # 1.9 shows its window while it routes, then saves and exits after -mp passes
    cmd = ['java', '-jar', JAR, '-de', DSN, '-do', SES, '-mp', '100']
    print(' '.join(cmd), flush=True)
    subprocess.run(cmd, timeout=1500, cwd=HERE)
    if not os.path.exists(SES):
        sys.exit('Freerouting wrote no session file')
    board = pcbnew.LoadBoard(PCB)
    if not pcbnew.ImportSpecctraSES(board, SES):
        sys.exit('SES import failed')
    return board


def pour(board):
    """GND on both layers over the whole board"""
    rect = board.GetBoardEdgesBoundingBox()
    x0, y0, x1, y1 = rect.GetLeft(), rect.GetTop(), rect.GetRight(), rect.GetBottom()
    gnd = board.FindNet('GND')
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(gnd)
        z.SetMinThickness(MM(0.25))
        z.SetLocalClearance(MM(0.3))
        # solid: thermal spokes get starved by the tracks around header pins
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        o = z.Outline()
        o.NewOutline()
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            o.Append(x, y)
        board.Add(z)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())


def main():
    board = route()
    pour(board)
    pcbnew.SaveBoard(PCB, board)
    tracks = [t for t in board.GetTracks() if t.GetClass() == 'PCB_TRACK']
    vias = [t for t in board.GetTracks() if t.GetClass() == 'PCB_VIA']
    print('saved %s: %d tracks, %d vias' % (PCB, len(tracks), len(vias)))


if __name__ == '__main__':
    main()
