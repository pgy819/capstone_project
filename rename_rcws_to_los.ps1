# RCWS -> LOS 파일/폴더 이름 바꾸기 (파일 내용은 이미 바뀐 상태)
# 실행: PowerShell에서  powershell -ExecutionPolicy Bypass -File "C:\capstone_project\rename_rcws_to_los.ps1"
$ErrorActionPreference = "Continue"

function Move-Path($repo, $from, $to) {
    $src = Join-Path $repo $from
    if (-not (Test-Path -LiteralPath $src)) { Write-Host "건너뜀(없음): $src"; return }
    $tracked = $false
    if (Test-Path (Join-Path $repo ".git")) {
        git -C $repo ls-files --error-unmatch -- $from *> $null
        $tracked = ($LASTEXITCODE -eq 0)
        if (-not $tracked) { $tracked = [bool](git -C $repo ls-files -- "$from/") }
    }
    if ($tracked) { git -C $repo mv -- $from $to; Write-Host "git mv  $from -> $to" }
    else { Rename-Item -LiteralPath $src -NewName (Split-Path $to -Leaf); Write-Host "rename  $from -> $to" }
}
function Remove-Build($p) { if (Test-Path -LiteralPath $p) { Remove-Item -LiteralPath $p -Recurse -Force; Write-Host "삭제(빌드 산출물): $p" } }

# ---- C:\capstone_project ----
$r = "C:\capstone_project"
Move-Path $r "tools/rcws_log.py"                    "tools/los_log.py"
Move-Path $r "exp/rcws_log_new.py"                  "exp/los_log_new.py"
Move-Path $r "rpi_tracker/config/rcws.ini"          "rpi_tracker/config/los.ini"
Move-Path $r "rpi_tracker/config/rcws_lin.ini"      "rpi_tracker/config/los_lin.ini"
Move-Path $r "rpi_tracker/config/rcws_custom2cls.ini" "rpi_tracker/config/los_custom2cls.ini"
Move-Path $r "tools/pi/rcws-launcher.service"       "tools/pi/los-launcher.service"
Move-Path $r "Claude outputs/stage2_fw_rcws5.zip"   "Claude outputs/stage2_fw_los5.zip"
Get-ChildItem "$r\tools\__pycache__" -Filter "rcws_log*.pyc" -ErrorAction SilentlyContinue | Remove-Item -Force
Remove-Build "$r\stm32_controller\.pio\build\rcws5"

# ---- C:\capstone_repo ----
$r = "C:\capstone_repo"
Move-Path $r "rcws_stage1/tools/rcws_log.py"                  "rcws_stage1/tools/los_log.py"
Move-Path $r "rcws_stage1/rpi/config/rcws.ini"                "rcws_stage1/rpi/config/los.ini"
Move-Path $r "rcws_stage1/rpi/config/rcws_lin.ini"            "rcws_stage1/rpi/config/los_lin.ini"
Move-Path $r "rcws_stage1/rpi/config/rcws_custom2cls.ini"     "rcws_stage1/rpi/config/los_custom2cls.ini"
Move-Path $r "rcws_stage1/tools/pi/rcws-launcher.service"     "rcws_stage1/tools/pi/los-launcher.service"
Move-Path $r "Claude outputs/stage2_fw_rcws5.zip"             "Claude outputs/stage2_fw_los5.zip"
Get-ChildItem "$r\rcws_stage1\tools\__pycache__" -Filter "rcws_log*.pyc" -ErrorAction SilentlyContinue | Remove-Item -Force
Remove-Build "$r\rcws_stage1\stm32_fw\.pio\build\rcws5"
Move-Path $r "rcws_stage1"                                    "los_stage1"

# ---- 졸작 폴더 ----
$r = "C:\Users\tommy\Desktop\fuking_do_it\졸작\2. 기획안\v2"
foreach ($n in "rcws_v22r1.tex","rcws_v22r2.tex","rcws_v24.tex") { Move-Path $r $n ($n -replace "^rcws","los") }
Get-ChildItem -LiteralPath $r -Filter "RCWS_*.pdf" -ErrorAction SilentlyContinue | ForEach-Object { Move-Path $r $_.Name ($_.Name -replace "^RCWS","LOS") }

Write-Host "`n완료. git 저장소는 'git status'로 확인한 뒤 커밋하세요."
