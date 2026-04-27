package photogrammetry.image;

import javax.imageio.ImageIO;
import java.awt.image.BufferedImage;
import java.io.*;
import java.nio.file.*;
import java.util.Locale;

public class RembgMaskGenerator {

    public static void main(String[] args) throws Exception {
        Path imagesDir = Path.of("C:\\Users\\aivar\\OneDrive\\Dators\\drone_v2"); //Path.of(args[0]);



        if (!Files.isDirectory(imagesDir)) {
            throw new IllegalArgumentException("Not a directory: " + imagesDir);
        }

        Path parent = imagesDir.getParent();
        String folderName = imagesDir.getFileName().toString();

        Path cutoutDir = parent.resolve(folderName + "_cutout");
        Path masksDir = parent.resolve(folderName + "_masks");

        Files.createDirectories(cutoutDir);
        Files.createDirectories(masksDir);

        try (DirectoryStream<Path> stream = Files.newDirectoryStream(imagesDir)) {
            for (Path imagePath : stream) {
                if (!Files.isRegularFile(imagePath)) {
                    continue;
                }

                if (!isImageFile(imagePath)) {
                    continue;
                }

                System.out.println("Processing: " + imagePath.getFileName());

                String originalName = imagePath.getFileName().toString();

                Path cutoutPath = cutoutDir.resolve(originalName + ".png");
                Path maskPath = masksDir.resolve(originalName + ".png");

                runRembg(imagePath, cutoutPath);
                createMaskFromAlpha(cutoutPath, maskPath);

                System.out.println("Saved mask: " + maskPath.getFileName());
            }
        }

        System.out.println("Done.");
        System.out.println("Cutouts folder: " + cutoutDir);
        System.out.println("Masks folder: " + masksDir);
    }

    private static boolean isImageFile(Path path) {
        String name = path.getFileName().toString().toLowerCase(Locale.ROOT);

        return name.endsWith(".jpg")
                || name.endsWith(".jpeg")
                || name.endsWith(".png")
                || name.endsWith(".webp")
                || name.endsWith(".bmp");
    }

    private static void runRembg(Path inputImage, Path outputPng) throws Exception {
        ProcessBuilder pb = new ProcessBuilder(
                "rembg",
                "i",
                inputImage.toString(),
                outputPng.toString()
        );

        pb.redirectErrorStream(true);

        Process process = pb.start();

        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(process.getInputStream()))) {

            String line;
            while ((line = reader.readLine()) != null) {
                System.out.println("[rembg] " + line);
            }
        }

        int exitCode = process.waitFor();

        if (exitCode != 0) {
            throw new RuntimeException(
                    "rembg failed for " + inputImage + " with exit code " + exitCode
            );
        }

        if (!Files.exists(outputPng)) {
            throw new RuntimeException("rembg did not create output file: " + outputPng);
        }
    }

    private static void createMaskFromAlpha(Path cutoutPng, Path maskPng) throws IOException {
        BufferedImage rgba = ImageIO.read(cutoutPng.toFile());

        if (rgba == null) {
            throw new IOException("Could not read cutout PNG: " + cutoutPng);
        }

        int width = rgba.getWidth();
        int height = rgba.getHeight();

        BufferedImage mask = new BufferedImage(
                width,
                height,
                BufferedImage.TYPE_BYTE_GRAY
        );

        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int argb = rgba.getRGB(x, y);
                int alpha = (argb >> 24) & 0xff;

                int value = alpha > 10 ? 255 : 0;
                int gray = (value << 16) | (value << 8) | value;

                mask.setRGB(x, y, gray);
            }
        }

        ImageIO.write(mask, "png", maskPng.toFile());
    }
}
