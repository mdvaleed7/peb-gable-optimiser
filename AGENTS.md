# peb-gable-optimiser working rules

Read [context](docs/engineering/PROJECT_CONTEXT.md), [decisions](docs/engineering/ENGINEERING_DECISIONS.md), [validation](docs/engineering/VALIDATION.md) and [roadmap](docs/engineering/ROADMAP.md) before editing.

Keep solver tests independent of OpenSTAAD. Run the commands in .github/workflows/tests.yml for solver changes. Never treat a successful optimisation as proof the design is acceptable.

Use a feature branch. Keep the existing style, document evidence and update the affected record with each change. Record jurisdiction, standard edition, amendments, units, load case and independent expected result before any code-dependent change. Stop for qualified review on safety-impacting changes.
