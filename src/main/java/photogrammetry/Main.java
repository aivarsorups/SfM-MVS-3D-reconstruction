package photogrammetry;

import nu.pattern.OpenCV;
import photogrammetry.config.PipelineConfig;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.Comparator;
import java.util.Set;

public class Main {
    private static final Set<String> VIDEO_EXTENSIONS = Set.of(
            "mp4", "mov"
    );

    public static void main(String[] args) throws IOException {
        OpenCV.loadLocally();
        //FrameQualityFilter.loadOpenCv("C:\\opencv\\build\\java\\x64\\opencv_java490.dll");
       // Path inputPath = Path.of( "C:\\SVN\\Project\\src\\main\\resources\\mag_test_video\\dron.mov");
        Path inputPath = Path.of("C:\\Users\\aivar\\OneDrive\\Dators\\drone_v2"); //Path.of(args[0]);
         //Path inputPath = Path.of("C:\\Users\\aivar\\OneDrive\\Dators\\magistra_darbs_p\\baroka\\openmvs_output.ply"); //Path.of(args[0]);



       // Path inputPath = Path.of("C:\\SVN\\Project\\src\\main\\resources\\mag_test_video\\room_v1t.ply");

        Path workspace = recreateWorkspace();

//        if (args.length == 0) {
//            System.err.println("Usage: java -jar app.jar <input_path>");
//            System.exit(1);
//        }

        if (!Files.exists(inputPath)) {
            System.err.println("Input path does not exist: " + inputPath);
            System.exit(1);
        }

        try {
            InputType inputType = detectInputType(inputPath);

            PipelineConfig config = PipelineConfig.createDefault(inputPath, workspace, inputType);
            System.out.println("Running pipeline");
            Path resultDir = Path.of("src", "main", "resources", "result")
                    .toAbsolutePath()
                    .normalize();
            Runner runner = new Runner();
            runner.run(config, resultDir);
            if(inputType!=InputType.PLY){
                copyResultFiles(resultDir);
            }
        } catch (Exception e) {
            System.err.println("Pipeline failed: " + e.getMessage());
            e.printStackTrace();
            throw new IOException("Input path is not a folder: " + e);
        }
    }

    private static Path recreateWorkspace() throws IOException {
        Path workspace = Path.of("src/main/resources/reconstruction_workspace")
                .toAbsolutePath()
                .normalize();

        if (Files.exists(workspace)) {
            try (var paths = Files.walk(workspace)) {
                paths
                        .sorted(Comparator.reverseOrder()) // сначала файлы, потом папки
                        .forEach(path -> {
                            try {
                                Files.delete(path);
                            } catch (IOException e) {
                                throw new RuntimeException("Failed to delete: " + path, e);
                            }
                        });
            }
        }

        Files.createDirectories(workspace);

        System.out.println("Workspace recreated: " + workspace);
        return workspace;
    }

    private static void copyResultFiles(Path resultDir) throws IOException {


        Files.createDirectories(resultDir);

        copyFile(
                Path.of("src/main/resources/reconstruction_workspace/openmvs/scene.ply"),
                resultDir.resolve("colmap_output.ply")
        );
        copyFile(
                Path.of("src/main/resources/reconstruction_workspace/mesh/meshed-poisson.ply"),
                resultDir.resolve("colmap_output_obj.ply")
        );
        copyFile(
                Path.of("src/main/resources/reconstruction_workspace/openmvs/scene_dense.ply"),
                resultDir.resolve("openmvs_output.ply")
        );

        copyFile(
                Path.of("src/main/resources/reconstruction_workspace/openmvs/scene_poisson.obj"),
                resultDir.resolve("openmvs.obj")
        );
    }

    private static void copyFile(Path source, Path target) throws IOException {
        source = source.toAbsolutePath().normalize();
        target = target.toAbsolutePath().normalize();

        if (!Files.exists(source)) {
            System.err.println("File not found, skipping: " + source);
            return;
        }

        Files.copy(source, target, StandardCopyOption.REPLACE_EXISTING);

        System.out.println("Copied: " + source + " -> " + target);
    }

    private static InputType detectInputType(Path path) {
        if (Files.isDirectory(path)) {
            return InputType.FOLDER;
        }

        if (!Files.isRegularFile(path)) {
            throw new IllegalArgumentException("Input is not a file or folder: " + path);
        }

        String extension = getExtension(path);

        if (VIDEO_EXTENSIONS.contains(extension)) {
            return InputType.VIDEO;
        }

        if (extension.equals("ply")) {
            return InputType.PLY;
        }

        throw new IllegalArgumentException("Unsupported input type: ." + extension);
    }

    private static String getExtension(Path path) {
        String fileName = path.getFileName().toString();
        int dotIndex = fileName.lastIndexOf('.');

        if (dotIndex == -1 || dotIndex == fileName.length() - 1) {
            return "";
        }

        return fileName.substring(dotIndex + 1).toLowerCase();
    }

}