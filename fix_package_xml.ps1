# PowerShell script to fix package.xml tag issue
# Run this script to replace <n> with <name> and </n> with </name>

$filePath = Join-Path $PSScriptRoot "package.xml"

if (Test-Path $filePath) {
    Write-Host "Reading package.xml..."
    $content = Get-Content $filePath -Raw
    
    Write-Host "Replacing <n> with <name> and </n> with </name>..."
    $content = $content -replace '<n>', '<name>'
    $content = $content -replace '</n>', '</name>'
    
    Write-Host "Writing updated package.xml..."
    Set-Content -Path $filePath -Value $content -NoNewline
    
    Write-Host "Done! package.xml has been fixed."
} else {
    Write-Host "Error: package.xml not found at $filePath"
    exit 1
}

