package photogrammetry.pipeline;


import photogrammetry.InputType;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

public class PointCloudProcessingPipeline {

    private Path pythonExe;
    private Path scriptsDir;
    private Path inputPointCloud;
    private Path outputDir;


    public void run(Path inputPointCloud, Path resultDir) {
        try {
            this.pythonExe = getPythonPath();
            this.scriptsDir = Path.of("scripts");
            this.inputPointCloud = inputPointCloud;
            this.outputDir = resultDir;
//            inputType = null;
//            if (inputType != null) {
//                runFullPipeline();
//            } else {
                runMesh(inputPointCloud);
            //}
            // Или отдельно:
            // pipeline.detectPlanes();
            // pipeline.removeCeiling();
            // pipeline.removeFloor();
            // pipeline.rebuildFloor();

        } catch (Exception e) {
            e.printStackTrace();
            System.exit(1);
        }
    }


//    public PointCloudProcessingPipeline(
//            Path pythonExe,
//            Path scriptsDir,
//            Path inputPointCloud,
//            Path outputDir
//    ) {
//        this.pythonExe = pythonExe;
//        this.scriptsDir = scriptsDir;
//        this.inputPointCloud = inputPointCloud;
//        this.outputDir = outputDir;
//    }

    public void runMesh(Path inputPointCloud) throws IOException, InterruptedException {
        runPythonScript(
                scriptsDir.resolve("voxel_sample3.py"),
                inputPointCloud,
                outputDir
        );
    }

    public void detectPlanes() throws IOException, InterruptedException {
        runPythonScript(
                scriptsDir.resolve("detect_planes.py"),
                inputPointCloud,
                outputDir
        );
    }

    public void removeCeiling() throws IOException, InterruptedException {
        runPythonScript(
                scriptsDir.resolve("remove_ceiling.py"),
                inputPointCloud,
                outputDir
        );
    }

    public void removeFloor() throws IOException, InterruptedException {
        runPythonScript(
                scriptsDir.resolve("remove_floor.py"),
                inputPointCloud,
                outputDir
        );
    }

    public void rebuildFloor() throws IOException, InterruptedException {
        runPythonScript(
                scriptsDir.resolve("rebuild_floor.py"),
                inputPointCloud,
                outputDir
        );
    }

    public void runFullPipeline() throws IOException, InterruptedException {
        detectPlanes();
        removeCeiling();
        removeFloor();
        rebuildFloor();
    }

    private void runPythonScript(
            Path scriptPath,
            Path inputPath,
            Path outputPath
    ) throws IOException, InterruptedException {

        validateFileExists(pythonExe, "Python executable");
        validateFileExists(scriptPath, "Python script");
        validateFileExists(inputPath, "Input point cloud");

        Files.createDirectories(outputPath);

        List<String> command = new ArrayList<>();
        command.add(pythonExe.toString());
        command.add(scriptPath.toString());

        command.add("--input");
        command.add(inputPath.toString());

        command.add("--output");
        command.add(outputPath.toString());

        System.out.println();
        System.out.println("Running script:");
        System.out.println("  " + scriptPath);
        System.out.println("Input:");
        System.out.println("  " + inputPath);
        System.out.println("Output:");
        System.out.println("  " + outputPath);
        System.out.println();

        ProcessBuilder processBuilder = new ProcessBuilder(command);
        processBuilder.redirectErrorStream(true);

        Process process = processBuilder.start();

        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(process.getInputStream())
        )) {
            String line;
            while ((line = reader.readLine()) != null) {
                System.out.println("[python] " + line);
            }
        }

        int exitCode = process.waitFor();

        if (exitCode != 0) {
            throw new RuntimeException(
                    "Python script failed with exit code "
                            + exitCode
                            + ": "
                            + scriptPath
            );
        }

        System.out.println("Finished successfully:");
        System.out.println("  " + scriptPath);
    }

    private void validateFileExists(Path path, String label) {
        if (path == null || !Files.exists(path)) {
            throw new IllegalArgumentException(
                    label + " does not exist: " + path
            );
        }
    }

    public static void main(String[] args) {
        try {
            Path python = getPythonPath();
//            PointCloudProcessingPipeline pipeline =
//                    new PointCloudProcessingPipeline(
//                            python,
//                            Path.of("C:\\SVN\\Project\\scripts\\test"),
//                            Path.of("C:\\SVN\\Project\\src\\main\\resources\\mag_test_video\\room_v1t.ply"),
//                            Path.of("C:\\SVN\\Project\\output")
//                    );

            // Можно запускать всё:
            //  pipeline.runFullPipeline();

            // Или отдельно:
            // pipeline.detectPlanes();
            // pipeline.removeCeiling();
            // pipeline.removeFloor();
            // pipeline.rebuildFloor();

        } catch (Exception e) {
            e.printStackTrace();
            System.exit(1);
        }
    }

    public static Path getPythonPath() throws IOException, InterruptedException {
        ProcessBuilder pb = new ProcessBuilder("cmd.exe", "/c", "where python");
        pb.redirectErrorStream(true);

        Process process = pb.start();

        List<String> lines = new ArrayList<>();

        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(process.getInputStream(), StandardCharsets.UTF_8)
        )) {
            String line;
            while ((line = reader.readLine()) != null) {
                line = line.trim();
                if (!line.isEmpty()) {
                    lines.add(line);
                }
            }
        }

        int exitCode = process.waitFor();

        if (exitCode != 0 || lines.isEmpty()) {
            throw new IllegalStateException(
                    "Python executable not found. Command failed: where python"
            );
        }

        for (String line : lines) {
            Path candidate = Path.of(line);

            if (!Files.exists(candidate)) {
                continue;
            }

            // WindowsApps/python.exe часто является алиасом Microsoft Store.
            // Его лучше пропустить.
            String lower = candidate.toString().toLowerCase();
            if (lower.contains("\\windowsapps\\python.exe")) {
                continue;
            }

            if (isWorkingPython(candidate)) {
                return candidate;
            }
        }

        throw new IllegalStateException(
                "No working Python executable found. where python returned: " + lines
        );
    }

    private static boolean isWorkingPython(Path pythonPath) {
        try {
            ProcessBuilder pb = new ProcessBuilder(
                    pythonPath.toString(),
                    "--version"
            );

            pb.redirectErrorStream(true);

            Process process = pb.start();
            int exitCode = process.waitFor();

            return exitCode == 0;
        } catch (Exception e) {
            return false;
        }
    }
}