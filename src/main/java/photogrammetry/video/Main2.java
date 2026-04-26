package photogrammetry.video;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Set;

public class Main2 {

    private static final Set<String> VIDEO_EXTENSIONS = Set.of(
            "mp4", "mov"
    );

    public static void main(String[] args) {
        if (args.length == 0) {
            System.err.println("Usage: java -jar app.jar <input_path>");
            System.exit(1);
        }

        Path inputPath = Path.of(args[0]);

        if (!Files.exists(inputPath)) {
            System.err.println("Input path does not exist: " + inputPath);
            System.exit(1);
        }

        try {
            InputType inputType = detectInputType(inputPath);

            switch (inputType) {
                case FOLDER -> runFolderPipeline(inputPath);
                case VIDEO -> runVideoPipeline(inputPath);
                case PLY -> runPlyPipeline(inputPath);
            }

        } catch (Exception e) {
            System.err.println("Pipeline failed: " + e.getMessage());
            e.printStackTrace();
            System.exit(1);
        }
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

    private static void runFolderPipeline(Path folderPath) throws IOException, InterruptedException {
        System.out.println("Running folder/photo pipeline for: " + folderPath);

        // Например:
        // 1. Проверить фотографии
        // 2. Запустить COLMAP feature_extractor
        // 3. Запустить matcher
        // 4. Запустить mapper
        // 5. Dense reconstruction / mesh

        PhotoFolderPipeline pipeline = new PhotoFolderPipeline();
        pipeline.run(folderPath);
    }

    private static void runVideoPipeline(Path videoPath) throws IOException, InterruptedException {
        System.out.println("Running video pipeline for: " + videoPath);

        // Например:
        // 1. Извлечь кадры из видео
        // 2. Потом запустить тот же pipeline, что для папки

        VideoPipeline pipeline = new VideoPipeline();
        pipeline.run(videoPath);
    }

    private static void runPlyPipeline(Path plyPath) throws IOException, InterruptedException {
        System.out.println("Running PLY pipeline for: " + plyPath);

        // Например:
        // 1. Загрузить .ply
        // 2. Очистить point cloud
        // 3. Создать mesh
        // 4. Экспортировать .obj / .glb

        PlyPipeline pipeline = new PlyPipeline();
        pipeline.run(plyPath);
    }
}