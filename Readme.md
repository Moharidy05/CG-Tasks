# Computational Geometry

A Windows desktop application for drawing geometric data and exploring computational geometry algorithms. The project is written in C# and uses WPF for its graphical interface.

## Features

- Draw points, line segments, and polygons on an interactive canvas.
- Select an algorithm and view its output on a result canvas.
- Save and load datasets in the project’s `.cgds` format.
- Use shared geometry types and helper methods for operations such as orientation tests, point-in-triangle checks, and point-on-segment checks.

## Project structure

| Project | Purpose |
| --- | --- |
| `CGUI` | WPF desktop interface, drawing canvas, and dataset load/save actions. |
| `CGAlgorithms` | Algorithm interface and computational geometry implementations. |
| `CGUtilities` | Geometry types, helper methods, enums, and `.cgds` translators. |
| `CGAlgorithmsUnitTest` | MSTest cases for the algorithms. |
| `CGUtilitiesUnitTest` | MSTest cases for geometry utilities. |

The GUI discovers algorithm classes derived from `CGAlgorithms.Algorithm` and lists them in its algorithm selector. Each algorithm receives points, lines, and polygons and returns results through output collections.

## Algorithm status

The following convex hull algorithms are implemented and have corresponding tests in this project:

- Graham Scan
- Extreme Segments
- Extreme Points

The project also contains starter classes for Jarvis March, Incremental, Quick Hull, Divide and Conquer, Sweep Line segment intersection, and polygon triangulation algorithms. Those classes may still be incomplete.

## Requirements

- Windows
- .NET Framework 4.8 Developer Pack
- Visual Studio with desktop development tools, or Visual Studio Build Tools with MSBuild
- MSTest packages are restored through NuGet during the restore step

## Build

Open PowerShell or a Visual Studio Developer PowerShell in the folder containing `CGPackage.sln`, then restore packages and build the solution:

```powershell
msbuild .\CGPackage.sln /t:Restore /p:Configuration=Debug /p:Platform="Any CPU"
msbuild .\CGPackage.sln /t:Build /p:Configuration=Debug /p:Platform="Any CPU"
```

## Run the application

Open `CGPackage.sln` in Visual Studio, set `CGUI` as the startup project if needed, and press **F5**. The VS Code launch configuration is also available in `.vscode/launch.json`.

### Basic interaction

- Click the canvas to add a point.
- Drag with the left mouse button to add a line segment.
- Use the right mouse button to draw polygon edges. Press **Space** to close the current polygon.
- Choose an algorithm from the selector to display its result.
- Use **Save** and **Load** to work with `.cgds` datasets.

## Run tests

Build the solution first. From a Visual Studio Developer PowerShell where `vstest.console.exe` is available, run an individual convex hull suite with a filter:

```powershell
vstest.console.exe .\CGAlgorithmsUnitTest\bin\Debug\CGAlgorithmsUnitTest.dll /TestCaseFilter:FullyQualifiedName~GrahamScan
vstest.console.exe .\CGAlgorithmsUnitTest\bin\Debug\CGAlgorithmsUnitTest.dll /TestCaseFilter:FullyQualifiedName~ExtremeSegments
vstest.console.exe .\CGAlgorithmsUnitTest\bin\Debug\CGAlgorithmsUnitTest.dll /TestCaseFilter:FullyQualifiedName~ExtremePoints
```

Run the geometry utility tests with:

```powershell
vstest.console.exe .\CGUtilitiesUnitTest\bin\Debug\CGUtilitiesUnitTest.dll
```

The algorithm test project also contains tests for algorithms that are still starter implementations, so running the entire algorithm test assembly can include failures unrelated to the three completed convex hull algorithms listed above.

## License

See [LICENSE](LICENSE) for license information.
