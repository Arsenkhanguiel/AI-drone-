# Contributing to Autonomous Precision Landing System

Thank you for your interest in contributing! This document provides guidelines for contributing to the project.

## 🌟 Ways to Contribute

- 🐛 Report bugs
- 💡 Suggest new features
- 📝 Improve documentation
- 🔧 Submit code improvements
- ✅ Add tests
- 🎨 Enhance UI/visualization

## 🚀 Getting Started

1. **Fork the repository**
2. **Clone your fork**
   ```bash
   git clone https://github.com/your-username/autonomous-precision-landing.git
   ```
3. **Create a branch**
   ```bash
   git checkout -b feature/your-feature-name
   ```

## 📋 Development Process

### Code Style

- Follow PEP 8 guidelines
- Use meaningful variable names
- Add docstrings to all functions/classes
- Include type hints where appropriate

Example:
```python
def fly_xy(self, x: float, y: float) -> None:
    """
    Fly to a relative position.
    
    Args:
        x (float): Distance in x direction (cm)
        y (float): Distance in y direction (cm)
    """
    pass
```

### Testing

- Add unit tests for new features
- Ensure all tests pass before submitting
- Test on actual hardware when possible

```bash
python -m pytest tests/
```

### Documentation

- Update README.md if adding features
- Add docstrings to new functions
- Update relevant documentation files

## 🐛 Reporting Bugs

Use the issue tracker with the following information:

**Bug Report Template:**
```markdown
## Description
Brief description of the bug

## Steps to Reproduce
1. Step one
2. Step two
3. Step three

## Expected Behavior
What should happen

## Actual Behavior
What actually happens

## Environment
- Python version:
- OpenCV version:
- Hardware:
- OS:

## Logs
```
Relevant log output
```
```

## 💡 Suggesting Features

**Feature Request Template:**
```markdown
## Feature Description
Clear description of the proposed feature

## Use Case
Why is this feature needed?

## Proposed Implementation
How could this be implemented?

## Alternatives Considered
What other approaches were considered?
```

## 📬 Pull Request Process

1. **Update documentation** if needed
2. **Add tests** for new features
3. **Ensure all tests pass**
4. **Update CHANGELOG.md**
5. **Create detailed PR description**

### PR Description Template
```markdown
## Changes
- List of changes made

## Related Issues
Closes #123

## Testing
- [ ] Unit tests added/updated
- [ ] Tested on hardware
- [ ] Documentation updated

## Screenshots/Videos
If applicable
```

## 🎯 Priority Areas

Current priorities for contributions:

1. **Testing**: More comprehensive unit and integration tests
2. **Documentation**: Video tutorials and setup guides
3. **Simulation**: Gazebo or other simulator integration
4. **Multi-platform**: Windows and macOS support
5. **Performance**: Optimization and profiling

## 🔍 Code Review

All submissions require review. We aim to:
- Provide feedback within 48 hours
- Be constructive and respectful
- Help improve code quality

## 📜 License

By contributing, you agree that your contributions will be licensed under the MIT License.

## 🙋 Questions?

Feel free to:
- Open an issue for questions
- Join our discussions
- Email the maintainer

## 🎉 Recognition

Contributors will be:
- Listed in CONTRIBUTORS.md
- Mentioned in release notes
- Given credit in documentation

Thank you for contributing! 🚁
