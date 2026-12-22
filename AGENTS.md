# `peb-gable-optimiser` — Permanent Engineering & Development Standards (Pure C# / .NET 10)

Read [`PROJECT_CONTEXT.md`](docs/engineering/PROJECT_CONTEXT.md), [`ENGINEERING_DECISIONS.md`](docs/engineering/ENGINEERING_DECISIONS.md), [`VALIDATION.md`](docs/engineering/VALIDATION.md), [`VERIFICATION_MATRIX.md`](docs/engineering/VERIFICATION_MATRIX.md), and [`ROADMAP.md`](docs/engineering/ROADMAP.md) before editing.

## 1. Repository Role & Architecture
- **Role:** 100% native **C# (.NET 10)** structural analysis, IS 800:2007 preliminary member sizing (2026 sizing held pending implementation and validation), tapered welded-I PEB portal frame optimiser, and STAAD.Pro `.std` / `.ANL` / OpenSTAAD automation engine (`src-dotnet/PebOptimiser.sln`).
- **Core Modules (`src-dotnet/PebOptimiser.Core/`):**
  - `BandedSpdSolver.cs` — Banded SPD Cholesky solver.
  - `Is800Engine.cs` & `TaperBuckling.cs` — IS 800:2007 (LSM + Amd. 1) & IS 800:2026 section classification, shear, tension-field, LTB, Cl. 9.3.2.2 interaction, and tapered flexible-web buckling eigenproblem.
  - `Model/` — `FrameInput.cs`, `FrameModel.cs`, `Is875WindCpe.cs`, `StdExporter.cs`.
  - `Solver/LinearFrame2D.cs` — 2D banded P-Delta, SLS, and Horne buckling solver.
  - `Optimisation/` — `PebEvaluator.cs`, `PebOptimiserModels.cs`, `PebSearchOptimiser.cs`.
  - `Staad/` — `HeadlessStaadRunner.cs`, `StaadAnlParser.cs`, `OpenStaadComClient.cs`.
- **Desktop GUI (`src-dotnet/PebOptimiser.Ui/`):** Windows 11 Fluent Design desktop workbench built on `WPF-UI` (`lepoco/wpfui` 4.3.0, `net10.0-windows`, `UseWPF=true`, `TreatWarningsAsErrors=true`) wired directly to `PebOptimiser.Core` with zero duplicated calculation logic. Builds on `windows-latest` CI; `ubuntu-latest` CI builds cross-platform `Core` + `Cli` + `Tests`.

## 2. Governing Design Codes, Units & Invariants
- **Standards:** IS 800:2007 (LSM, + Amendment 1), IS 800:2026 draft (preliminary welded-I portals only — review hold applies), and IS 875 (Part 3):2015.
- **Units:** Internal solver uses `m`, `kN`, `kN·m`, `MPa`, `kg`; fabrication dimensions in `mm`.
- **Mandatory Calculation Invariants:**
  - `Is800Engine.cs` Cl. 9.3.2.2: `Kz >= 1.0` floor when `lambda_z < 0.2` across I-sections, tubes, and double angles; `KLT >= 0.0` non-negativity clamp.
  - Do NOT relax internal flange/tapered resistance to match unconservative STAAD `MTH 2` gross `Ze` behavior; retain the documented conservative check (see `ENGINEERING_DECISIONS.md`).
  - Shear area of welded I-sections is `d * tw` (Cl. 8.4.1.1), NOT `h * tw`.
  - `BandedSpdSolver.cs` optimizations MUST maintain numerical equivalence (`maxdiff <= 1e-12`) against reference solves.

## 3. Mandatory Build & Regression Gate
```powershell
dotnet test src-dotnet/PebOptimiser.sln -c Release --nologo
dotnet run --project src-dotnet/PebOptimiser.Cli/PebOptimiser.Cli.csproj -c Release -- --optimise --single-span 20
```
- **Honest Verification Reporting:** Automated CI tests verify the internal FE/IS 800 solver, `.std` exporter, and `.ANL` parser ONLY; live STAAD.Pro verification requires a licensed Windows STAAD.Pro installation and must be reported separately.

## 4. Git & Change Management
- Default branch: `main`. Keep `angles_is808.json`, `tubes_is4923.json`, and `demo/demo_compare_crane.json` intact. Update `VALIDATION.md` & `VERIFICATION_MATRIX.md` with exact benchmark deltas on any engineering change.
