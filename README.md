# PEB Gable Optimiser

A **preliminary 2D plane-portal sizing tool**, with Windows WPF and CLI entry points, for welded-I steel portals and optional STAAD.Pro screening. It is not a project design, certification, or fabrication tool.

## Supported scope

- Preliminary welded-I portal sizing uses the **IS 800:2007** path. IS 800:2026 resistance is not implemented/verified for sizing and is blocked; analysis-only fixtures do not change that.
- The supported built-in sizing example is a synthetic single-span portal. Multi-span demo wind values are blocked in the UI/CLI. Programmatic multi-span use requires project-reviewed wind coefficients and a matching geometry snapshot.
- Internal calculations use a centroidal 2D solver with axial and strong-axis bending flexibility integrated through the physical taper; they screen gravity/lateral cases, second-order response, displacement, and member utilization. They do not establish out-of-plane stability, brace adequacy, connection resistance, or local/distortional web stability. The catalogue search does not prove global optimality or a fabrication cost.
- Native STAAD.Pro comparison requires a separately installed, properly licensed Windows STAAD.Pro. STAAD model exports contain synthetic or user-entered model inputs only; no Bentley executable, DLL, license, or vendor data is bundled. A screened result is **not design verified**. Confirm adopted loads, model parity, serviceability, equilibrium, stability and all project checks independently before engineering use.

## Build and run

Use supported **.NET 10 LTS**. The repository pins the measured SDK feature band in `global.json`. The Windows UI uses WPF-UI 4.3.0; Core and CLI are cross-platform. For tracked dependencies, run package restore normally and review NuGet advisories.

```powershell
dotnet build src-dotnet/PebOptimiser.sln -c Release
dotnet test src-dotnet/PebOptimiser.Tests/PebOptimiser.Tests.csproj -c Release --no-build
dotnet run --project src-dotnet/PebOptimiser.Ui/PebOptimiser.Ui.csproj -c Release
dotnet run --project src-dotnet/PebOptimiser.Cli/PebOptimiser.Cli.csproj -c Release -- --optimise --single-span 20
```

On Windows, export to a new folder with `--export-std <folder>`. The iterative buckling export defaults to 15 steps; `--buckling-maxsteps 35` is a documented convergence-control option, not an acceptance criterion. `--staad-verify <folder>` runs and screens the required ULS/MTH2 and SLS outputs in an isolated run folder, not MTH1/buckling or automatic design verification. Nonconverged factor trials must not be used.

The `build-exe` GitHub Actions workflow is run manually or by a version tag and builds standalone Windows x64 CLI and WPF artifacts. Source and source-build instructions do not themselves grant redistribution rights: this repository does not include a project-wide license. Third-party components are subject to their own terms. Do not describe the project as open source solely because its source can be viewed.

## What the benchmark establishes

For a frozen **synthetic 20 m** portal, on the IS 800:2007 comparison path, the prior midpoint model had 40/700 displacement components outside the declared tolerance; the integrated model had 0/700 outside 0.10 mm + 2%, maximum absolute difference 0.047 mm. The qualified Windows STAAD fixture returned 24/24 MTH1 and MTH2 member checks, 49 force-equilibrium/load cases within comparison tolerance, and seven converged iterative buckling cases at the explicit 35-step cap. The governing gravity factor was approximately 6.9805 externally and 6.9856 internally. This evidence is a single fixture and does not extend to real projects, other material/code editions, other portal configurations, or general stability/signoff. [Engineering validation notes](docs/engineering/VALIDATION.md) distinguish historical findings from scope limits.
