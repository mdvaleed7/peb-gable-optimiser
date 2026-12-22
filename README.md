# PEB Multi-Span 2D Frame Optimiser & STAAD.Pro Bridge (Pure C# / .NET 8)

**Preliminary sizing only.** The WPF UI and CLI do not size multi-span demo inputs with unreviewed wind coefficients. Core multi-span sizing needs reviewed coefficients and a matching `MultiSpanWindBasis()` snapshot (`VerifiedMultiSpanInputs`). STAAD output screening is not design acceptance: verify MTH1 where applicable, serviceability limits, equilibrium, stability and model parity separately. A historical 15 m trial passed internally but failed 10 STAAD checks; the corrected web-buckling check rejects it. Internal and STAAD utilisations are not interchangeable. See [validation evidence and limits](docs/engineering/VALIDATION.md).

## Architecture (`src-dotnet/PebOptimiser.sln`)

100% native **C# (.NET 8)** with zero Python runtime dependencies:

| Project / Module | Role |
|---|---|
| `PebOptimiser.Core/BandedSpdSolver.cs` | Banded symmetric positive-definite (SPD) Cholesky solver (`2.54x` faster than SciPy LAPACK) |
| `PebOptimiser.Core/Is800Engine.cs` | IS 800:2007 (LSM + Amd. 1) & IS 800:2026 welded-I, hollow-section (IS 4923), and double-angle (IS 808) checks (`88x–229x` faster than Python; exact 12-decimal parity; enforces `Kz >= 1.0` & `KLT >= 0.0`) |
| `PebOptimiser.Core/TaperBuckling.cs` | Tapered flexible-web lateral-torsional buckling eigenproblem (Andrade 2007 benchmarks) |
| `PebOptimiser.Core/Model/` | `FrameInput`, `FrameModel`, `Is875WindCpe` (IS 875 Part 3:2015), `StdExporter` (STAAD.Pro `.std` ULS P-Delta, SLS, Buckling) |
| `PebOptimiser.Core/Solver/LinearFrame2D.cs` | 2D banded P-Delta (`(K - Kg) u = F`), SLS deflection/drift, and Horne buckling factor `lambda_cr` solver |
| `PebOptimiser.Core/Optimisation/` | `PebEvaluator` & multi-core `PebSearchOptimiser` (`~9.8x` faster than 4-process Python; ~441 full P-Delta analyses/sec on 2x24 m demo) |
| `PebOptimiser.Core/Staad/` | `HeadlessStaadRunner` (`SProStaad.exe`), `StaadAnlParser` (`.ANL` forces, displacements, buckling, IS 800 ratios), `OpenStaadComClient` |
| `PebOptimiser.Ui` | **WPF-UI 4.3.0** (`lepoco/wpfui`) Windows 11 Fluent Design desktop engineering workbench — live 2D tapered frame & D/C canvas, async multi-core optimiser, IS 800 station grid, CSV & STAAD `.std` export, Headless STAAD.Pro verify, Dark/Light themes |
| `PebOptimiser.Cli` | Standalone CLI (`--check \| --optimise`, `--two-span \| --single-span <m>`, `--export-std <dir>`, `--staad-verify <dir>`) |
| `PebOptimiser.Bench` | Throughput & parity benchmark harness |
| `PebOptimiser.Tests` | **28 xUnit tests** covering analytical parity, IS 800:2007/2026 checks, P-Delta, `.std` export, `.ANL` parsing, and full optimisation |

## Engineering Data Catalogues
- `angles_is808.json` — IS 808-2021 double equal angle section catalogue
- `tubes_is4923.json` — IS 4923-2017 SHS/RHS hollow section catalogue
- `demo/demo_compare_crane.json` — Reference 2-span crane comparison input

## Build, Test & Run

```powershell
# Build & run full 28-test xUnit regression suite (TreatWarningsAsErrors=true)
dotnet test src-dotnet/PebOptimiser.sln -c Release --nologo

# Launch the WPF-UI 4.3.0 Windows 11 Fluent Design Desktop Workbench (Windows x64)
dotnet run --project src-dotnet/PebOptimiser.Ui/PebOptimiser.Ui.csproj -c Release

# Check or optimise built-in single-span / 2x24 m two-span PEB demos via CLI
dotnet run --project src-dotnet/PebOptimiser.Cli/PebOptimiser.Cli.csproj -c Release -- --check --two-span
dotnet run --project src-dotnet/PebOptimiser.Cli/PebOptimiser.Cli.csproj -c Release -- --optimise --single-span 20

# Run numerical & P-Delta benchmarks
dotnet run --project src-dotnet/PebOptimiser.Bench/PebOptimiser.Bench.csproj -c Release

# Publish standalone Windows x64 executables (WPF-UI Desktop App + CLI)
dotnet publish src-dotnet/PebOptimiser.Ui/PebOptimiser.Ui.csproj -c Release -r win-x64 --self-contained true -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true -o dist/win-x64/ui
dotnet publish src-dotnet/PebOptimiser.Cli/PebOptimiser.Cli.csproj -c Release -r win-x64 --self-contained true -p:PublishSingleFile=true -p:EnableCompressionInSingleFile=true -o dist/win-x64/cli
```

## IS 800:2026 Review Hold & Limitations
- **IS 800:2026:** sizing is blocked. Analysis-only export fixtures do not implement or verify IS 800:2026 resistance.
- **Conventions:** Internal units `m`, `kN`, `kN·m`, `MPa`, `kg`; fabrication dimensions in `mm`; STAAD export uses `METER KN`, XY plane, Y up, deeper end first (`TAPERED f1 >= f3`).
- **STAAD.Pro Verification:** Live STAAD.Pro runs require a licensed Windows STAAD.Pro installation (`SProStaad.exe` or `PEB_STAAD_EXE`). See [`docs/engineering/VALIDATION.md`](docs/engineering/VALIDATION.md) for verified portal comparison evidence.

### Native STAAD qualification notes

- The internal tapered element integrates sectional axial and strong-axis bending flexibility along the actual start-to-end taper. It uses consistent equivalent loads for uniform member loads and the linearly varying weight of tapered steel. This is still a centroidal 2D beam model, with no tapered shear-deformation, member offsets, lateral-torsional or local/distortional buckling assessment implied.
- The exported iterative buckling command keeps the 15-step baseline. Use CLI options such as `--export-std <new-folder> --buckling-maxsteps 35` for a separately documented convergence run. This changes only the exported iteration cap and does not certify converged factors or run buckling automatically; inspect the per-case outcome. Do not use a final trial value when the case reports nonconvergence.

On a frozen synthetic 20 m portal, an unchanged native STAAD SLS export/report pair was replayed before and after this solver change. The predeclared comparison limit was 0.10 mm plus 2% of the larger absolute displacement for each component. The midpoint solver exceeded it in 40 of 700 components (1.565 mm largest absolute difference); the integrated solver exceeded it in 0 of 700 (0.04690 mm largest absolute difference). This is one benchmark, not project acceptance. The same solver workflow must still screen model parity, design assumptions, load basis, out-of-plane effects and separately assess any unsupported checks.
