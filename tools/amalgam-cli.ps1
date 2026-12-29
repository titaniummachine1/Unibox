param(
	[Parameter(Position = 0, Mandatory = $true)][string]$Command,
	[Parameter(Position = 1, ValueFromRemainingArguments = $true)][string[]]$Rest
)

$ErrorActionPreference = 'Stop'

function Send-Pipe([string]$Line) {
	$pipe = New-Object System.IO.Pipes.NamedPipeClientStream('.', 'amalgam_cli', [System.IO.Pipes.PipeDirection]::InOut)
	try {
		$pipe.Connect(2000)
		$utf8 = New-Object System.Text.UTF8Encoding($false)
		$writer = New-Object System.IO.StreamWriter($pipe, $utf8, 4096, $true)
		$writer.AutoFlush = $true
		$writer.WriteLine($Line)
		$reader = New-Object System.IO.StreamReader($pipe, $utf8, $false, 4096, $true)
		$response = $reader.ReadLine()
		if ($null -eq $response) { return 'ERR no response' }
		return $response
	}
	finally {
		$pipe.Dispose()
	}
}

$argText = if ($Rest) { $Rest -join ' ' } else { '' }

if ($Command -eq 'shot') {
	$out = $argText.Trim().Trim('"')
	if ($out -eq '') { Write-Output 'ERR usage: shot <path>'; exit 1 }
	if ($out.ToLowerInvariant().EndsWith('.png')) {
		$tmp = Join-Path ([System.IO.Path]::GetTempPath()) ("amalgam_cli_" + [guid]::NewGuid().ToString('N') + '.bmp')
		$response = Send-Pipe "shot $tmp"
		if ($response -notlike 'OK *') { Write-Output $response; exit 1 }
		Add-Type -AssemblyName System.Drawing
		$img = [System.Drawing.Image]::FromFile($tmp)
		try { $img.Save($out, [System.Drawing.Imaging.ImageFormat]::Png) }
		finally { $img.Dispose() }
		Remove-Item -Force $tmp -ErrorAction SilentlyContinue
		Write-Output "OK $out"
	}
	else {
		Write-Output (Send-Pipe "shot $out")
	}
}
elseif ($Command -eq 'cmd') {
	Write-Output (Send-Pipe "cmd $argText")
}
else {
	$line = if ($argText) { "$Command $argText" } else { $Command }
	Write-Output (Send-Pipe $line)
}
