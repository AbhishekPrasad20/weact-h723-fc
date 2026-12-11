# Build the carrier board from scratch: place parts, autoroute, check and
# export everything JLCPCB needs.
#   powershell -ExecutionPolicy Bypass -File build.ps1          (everything)
#   powershell -ExecutionPolicy Bypass -File build.ps1 -NoRoute (only check and export the current board)
param([switch]$NoRoute)
$ErrorActionPreference = 'Stop'
$kicad = "$env:LOCALAPPDATA\Programs\KiCad\10.0\bin"
$py = "$kicad\python.exe"
$cli = "$kicad\kicad-cli.exe"
Set-Location $PSScriptRoot

if (-not $NoRoute) {
    & $py gen_board.py
    & $py route.py
}

New-Item -ItemType Directory -Force out, out\gerbers | Out-Null
Remove-Item out\gerbers\* -ErrorAction SilentlyContinue

# design rule check: errors, then everything (warnings included) for reading
& $cli pcb drc --severity-error --format report -o out\drc_errors.rpt carrier.kicad_pcb
& $cli pcb drc --severity-all --format report -o out\drc_all.rpt carrier.kicad_pcb

# Gerbers and drill files, zipped for upload
& $cli pcb export gerbers --subtract-soldermask -o out\gerbers `
    -l F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts carrier.kicad_pcb
& $cli pcb export drill --format excellon --excellon-separate-th -o out\gerbers\ carrier.kicad_pcb
Compress-Archive -Path out\gerbers\* -DestinationPath out\carrier_gerbers_jlcpcb.zip -Force

# pictures to check by eye
& $cli pcb render --side top --width 1800 --height 1800 --quality high -o out\render_top.png carrier.kicad_pcb
& $cli pcb render --side bottom --width 1800 --height 1800 --quality high -o out\render_bottom.png carrier.kicad_pcb
& $cli pcb export svg -l F.Cu,F.SilkS,Edge.Cuts --mode-single --fit-page-to-board -o out\top_copper.svg carrier.kicad_pcb
& $cli pcb export svg -l B.Cu,Edge.Cuts --mode-single --fit-page-to-board --mirror -o out\bottom_copper.svg carrier.kicad_pcb

Write-Host "done: out\carrier_gerbers_jlcpcb.zip"
