param(
    [Parameter(Mandatory=$true)]
    [string]$RunFolder,
    [double]$PedalTime = 1.0,
    [switch]$UpdateModels
)

$ErrorActionPreference = 'Stop'
$comsolBin = 'C:\Program Files\COMSOL\COMSOL64\Multiphysics\bin\win64'
$source = Get-Item -LiteralPath $RunFolder
if (!$source.PSIsContainer) { throw 'RunFolder must be a Simulink result folder.' }
$stage = Join-Path ([IO.Path]::GetTempPath()) ('disc-thermal-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $stage | Out-Null
$pedal = $PedalTime.ToString('G', [Globalization.CultureInfo]::InvariantCulture)
py (Join-Path $PSScriptRoot 'prepare_inputs.py') $source.FullName $stage --pedal-time $pedal
if ($LASTEXITCODE -ne 0) { throw "Input preparation failed. Work folder: $stage" }

$singleRoad = Test-Path -LiteralPath (Join-Path $stage 'Run_Metadata.json') -PathType Leaf
if ($singleRoad) {
    $cases = @(Get-Item -LiteralPath $stage)
    $resultRoot = Join-Path (Join-Path $PSScriptRoot 'results') $source.Name
} else {
    $cases = @(Get-ChildItem -LiteralPath $stage -Directory -Filter 'mu_*' | Sort-Object -Property {
        (Get-Content -LiteralPath (Join-Path $_.FullName 'Run_Metadata.json') -Raw | ConvertFrom-Json).road_mu
    } -Descending)
    if (!$cases) { throw "No road conditions found in $stage" }
    $resultRoot = Join-Path $source.Parent.FullName ('COMSOL_' + $source.Name)
}

function Invoke-ComsolProcess {
    param([string]$Work, [string]$Program, [string[]]$Arguments, [string]$Log)
    $process = Start-Process -FilePath (Join-Path $comsolBin $Program) -ArgumentList $Arguments `
        -WorkingDirectory $Work -PassThru -WindowStyle Hidden `
        -RedirectStandardOutput (Join-Path $Work "$Log.out") `
        -RedirectStandardError (Join-Path $Work "$Log.err")
    $process.WaitForExit()
    if ($process.ExitCode -ne 0) { throw "$Program failed. See the $Log logs in $Work" }
}

function Solve-RoadCondition {
    param([string]$Work)
    $javaPath = -join ($Work.Replace('\','/').ToCharArray() | ForEach-Object {
        if ([int]$_ -gt 127) { '\u{0:x4}' -f [int]$_ } else { [string]$_ }
    })
    foreach ($file in 'BuildDiscThermal.java','ExportDiscPlots.java') {
        $text = [IO.File]::ReadAllText((Join-Path $PSScriptRoot $file))
        [IO.File]::WriteAllText((Join-Path $Work $file), $text.Replace('__RUN_DIRECTORY__',$javaPath))
    }
    Invoke-ComsolProcess $Work 'comsolcompile.exe' @('BuildDiscThermal.java','ExportDiscPlots.java') 'compile'
    Invoke-ComsolProcess $Work 'comsolbatch.exe' @(
        '-inputfile','BuildDiscThermal.class','-outputfile','solve.mph','-batchlog','solve.log','-np','4'
    ) 'solve'
    py (Join-Path $PSScriptRoot 'plot_thermal.py') $Work
    if ($LASTEXITCODE -ne 0) { throw "Plotting failed. Work folder: $Work" }
    Invoke-ComsolProcess $Work 'comsolbatch.exe' @(
        '-inputfile','ExportDiscPlots.class','-outputfile','render.mph','-batchlog','render.log','-graphics','-np','2'
    ) 'render'
}

$modelFiles = @('Test2_FL_A_Thermal.mph','Test2_FL_B_Thermal.mph')
$resultFiles = @('Test2_FL_Summary.csv','Test2_FL_Thermal_Comparison.png',
    'A_FL_thermal.csv','B_FL_thermal.csv','A_FL_COMSOL_Temperature.png','B_FL_COMSOL_Temperature.png')
$processFiles = @('Run_Metadata.json','run_parameters.txt','A_FL_import.csv','B_FL_import.csv',
    'A_FL_thermal.txt','B_FL_thermal.txt','solve.log','solve.out','render.log')

foreach ($case in $cases) {
    Solve-RoadCondition $case.FullName
    foreach ($file in $resultFiles + $processFiles + $modelFiles) {
        if (!(Test-Path -LiteralPath (Join-Path $case.FullName $file) -PathType Leaf)) {
            throw "Missing $file in $($case.FullName)"
        }
    }
}

for ($i = 0; $i -lt $cases.Count; $i++) {
    $case = $cases[$i]
    $folder = if ($singleRoad) { $resultRoot } else { Join-Path $resultRoot $case.Name }
    $processFolder = Join-Path $folder 'analysis_process'
    New-Item -ItemType Directory -Path $folder,$processFolder -Force | Out-Null
    foreach ($file in $resultFiles) {
        Copy-Item -LiteralPath (Join-Path $case.FullName $file) -Destination $folder -Force
    }
    $caseProcess = $processFiles
    if (!$singleRoad) { $caseProcess += 'Wheel_Load_Verification.csv' }
    foreach ($file in $caseProcess) {
        Copy-Item -LiteralPath (Join-Path $case.FullName $file) -Destination $processFolder -Force
    }
    $modelFolder = if ($UpdateModels -and $i -eq 0) { $PSScriptRoot } else { $folder }
    foreach ($file in $modelFiles) {
        Copy-Item -LiteralPath (Join-Path $case.FullName $file) -Destination $modelFolder -Force
    }
}

if (!$singleRoad) {
    $summary = foreach ($case in $cases) {
        Import-Csv -LiteralPath (Join-Path $case.FullName 'Test2_FL_Summary.csv')
    }
    $summary | Export-Csv -LiteralPath (Join-Path $resultRoot 'Case_Summary.csv') -NoTypeInformation -Encoding UTF8
}
Write-Output $resultRoot
