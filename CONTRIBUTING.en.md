**English** | [日本語](CONTRIBUTING.md)

# Contribution guide

Thank you for considering a contribution to this repository.

## Bug reports

If you find a bug or a malfunction, please report it via GitHub Issues. The following information helps us respond smoothly:

- OS and compiler version (e.g. Ubuntu 22.04 / GCC 12.2)
- CMake version
- Eigen version
- Which model (1–5) it occurred in
- Steps to reproduce
- Expected behavior vs. actual behavior

## Improvement proposals

Proposals for new features, performance improvements, and documentation fixes are also welcome. Please discuss them on Issues first, then send a Pull Request.

## Pull requests

1. Fork the repository and create a working branch.
2. If your changes affect multiple models, state the scope of impact clearly in the PR description.
3. Follow the existing code style (indentation, naming conventions).
4. For changes that alter numerical results (e.g. numerical-integration accuracy settings), it helps to attach a comparison of `result.csv` before and after the change.

## What may be changed

This repository is a C++ reproduction of the numerical models from the original papers. Please keep the following in mind.

**Welcome changes**
- Bug fixes and resolving build errors
- Speeding up or parallelizing the numerical integration
- Improvements to the visualization scripts
- Enriching the documentation, fixing typos
- Support for new platforms

**Please discuss on an Issue before changing**
- The physical models or the equations of motion themselves (because they affect the correspondence with the original papers)
- Adding a new model
- Major changes to the directory structure

## License

Code contributed as a Pull Request is deemed to be agreed for release under this repository's [Apache License 2.0](LICENSE).
