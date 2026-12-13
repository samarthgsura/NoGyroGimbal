# STARFORGE live monitor: shows the gimbal's output and sends what you type (press Enter).
# Opens the port WITHOUT resetting the board. Close this window to free the port for the Arduino IDE.
param([string]$Port = 'COM5')
$Host.UI.RawUI.WindowTitle = "STARFORGE live monitor - $Port"
$p = New-Object System.IO.Ports.SerialPort $Port, 115200
$p.DtrEnable = $false; $p.RtsEnable = $false; $p.NewLine = "`n"
try { $p.Open() } catch { Write-Host "Cannot open $Port : $($_.Exception.Message)" -ForegroundColor Red; Write-Host "Close the Arduino Serial Monitor and run this again."; Read-Host "Enter to exit"; exit }
Write-Host "Connected to $Port. Type a command (arm, test, run, stop, disarm, config, jog r 2 ...) and press Enter." -ForegroundColor Cyan
Write-Host "Roll target while refitting the horn: about +0.8" -ForegroundColor Yellow
$typed = ''; $partial = ''
while ($true) {
  $partial += $p.ReadExisting()
  while ($partial.Contains("`n")) {
    $i = $partial.IndexOf("`n"); $line = $partial.Substring(0, $i).TrimEnd("`r"); $partial = $partial.Substring($i + 1)
    if ($line -match '^#') { Write-Host $line -ForegroundColor Green }
    elseif ($line -match '^roll\s+([+-]?[\d.]+)') {
      $r = [double]$Matches[1]
      $c = if ([math]::Abs($r - 0.8) -lt 3) { 'Green' } elseif ([math]::Abs($r - 0.8) -lt 15) { 'Yellow' } else { 'Red' }
      Write-Host $line -ForegroundColor $c
    } else { Write-Host $line }
  }
  while ([Console]::KeyAvailable) {
    $k = [Console]::ReadKey($true)
    if ($k.Key -eq 'Enter') { if ($typed) { $p.WriteLine($typed); Write-Host ">>> $typed" -ForegroundColor Cyan }; $typed = '' }
    elseif ($k.Key -eq 'Backspace') { if ($typed.Length) { $typed = $typed.Substring(0, $typed.Length - 1) } }
    else { $typed += $k.KeyChar }
    $Host.UI.RawUI.WindowTitle = "STARFORGE live monitor - $Port  |  typing: $typed"
  }
  Start-Sleep -Milliseconds 30
}
