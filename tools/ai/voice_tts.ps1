# voice_tts.ps1 OUT [-Rate 0] — 가산 F3 시험 음성 만들기: tools/ai/voice_testset.tsv 의 문장을 Windows 한국어 TTS
#   (Microsoft Heami) 로 16 kHz mono 16-bit wav (<id>.wav) 로. 반복할 수 있는 시험 세트 — 사람 육성 녹음은 따로 (results/f3_runs/wav)
#   powershell -ExecutionPolicy Bypass -File tools\ai\voice_tts.ps1 results\f3_eval\tts
param([Parameter(Mandatory = $true)][string]$Out, [int]$Rate = 0)
Add-Type -AssemblyName System.Speech
$list = Join-Path $PSScriptRoot 'voice_testset.tsv'
$s = New-Object System.Speech.Synthesis.SpeechSynthesizer
$s.SelectVoice('Microsoft Heami Desktop')
$s.Rate = $Rate
$fmt = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(16000, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono)
New-Item -ItemType Directory -Force $Out | Out-Null
$n = 0
foreach ($line in [System.IO.File]::ReadAllLines($list, [System.Text.Encoding]::UTF8)) {
    if ($line.Trim() -eq '' -or $line.StartsWith('#')) { continue }
    $p = $line.Split("`t")
    $s.SetOutputToWaveFile((Join-Path $Out ($p[0] + '.wav')), $fmt)
    $s.Speak($p[2])
    $n++
}
$s.SetOutputToNull()
"$n 개 wav → $Out"
