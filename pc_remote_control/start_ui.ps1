param(
  [string]$RobotHost = '192.168.1.204',
  [int]$Port = 8765,
  [string]$Token = ''
)

$ErrorActionPreference = 'Stop'
if ([string]::IsNullOrWhiteSpace($Token)) {
  $secureToken = Read-Host 'Enter the RDK remote-control token' -AsSecureString
  $credential = New-Object System.Net.NetworkCredential('', $secureToken)
  $Token = $credential.Password
}
if ($Token.Length -lt 8) {
  throw 'The remote-control token must contain at least 8 characters.'
}

$uiPath = Join-Path $PSScriptRoot 'windows\robot_remote_ui.py'
python $uiPath --host $RobotHost --port $Port --token $Token --auto-connect
