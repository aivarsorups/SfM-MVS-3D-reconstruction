package photogrammetry.image;

import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.Scalar;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import javax.imageio.ImageIO;
import java.awt.*;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.stream.Collectors;

public class FrameQualityFilter {

    public void filterFrames(Path inputDir,
                             Path outputDir,
                             double blurThreshold,
                             double duplicateThreshold) throws IOException {
        Files.createDirectories(outputDir);
        validateImagesHaveSameDimensions(inputDir);
        //normalizeInputImagesToSameSize(inputDir);
        List<Path> images = Files.list(inputDir)
                .sorted(Comparator.naturalOrder())
                .collect(Collectors.toList());

        Mat prevGray = null;
        int savedIndex = 0;

        for (Path imagePath : images) {
            Mat img = Imgcodecs.imread(imagePath.toString());
            if (img.empty()) continue;

            Mat gray = new Mat();
            Imgproc.cvtColor(img, gray, Imgproc.COLOR_BGR2GRAY);

            double blurScore = varianceOfLaplacian(gray);
            if (blurScore < blurThreshold) {
                System.out.println("blurScore: " + blurScore + " |  " + blurThreshold);
                System.out.println("Excluded blur" + imagePath.toString());
                continue;
            }

            boolean isDuplicate = false;
            if (prevGray != null) {
                double diff = meanAbsoluteDifference(prevGray, gray);
                if (diff < duplicateThreshold) {
                    isDuplicate = true;
                }
            }

            if (!isDuplicate) {
                Path out = outputDir.resolve(String.format("img_%06d.jpg", savedIndex++));
                Imgcodecs.imwrite(out.toString(), img);
                prevGray = gray.clone();
            } else {
                System.out.println("Excluded duplicate" + imagePath.toString());
            }
        }
    }

    private double varianceOfLaplacian(Mat gray) {
        Mat lap = new Mat();
        Imgproc.Laplacian(gray, lap, CvType.CV_64F);

        MatOfDouble mean = new MatOfDouble();
        MatOfDouble std = new MatOfDouble();
        Core.meanStdDev(lap, mean, std);

        double sigma = std.toArray()[0];
        return sigma * sigma;
    }

    private double meanAbsoluteDifference(Mat a, Mat b) {
        Mat resizedB = new Mat();
        if (a.size().equals(b.size())) {
            resizedB = b;
        } else {
            Imgproc.resize(b, resizedB, a.size());
        }

        Mat diff = new Mat();
        Core.absdiff(a, resizedB, diff);
        Scalar mean = Core.mean(diff);
        return mean.val[0];
    }

    private void validateImagesHaveSameDimensions(Path imageDir) throws IOException {
        if (!Files.exists(imageDir)) {
            throw new IOException("Input folder does not exist: " + imageDir);
        }

        if (!Files.isDirectory(imageDir)) {
            throw new IOException("Input path is not a folder: " + imageDir);
        }

        var imageFiles = Files.list(imageDir)
                .filter(Files::isRegularFile)
                .filter(this::isImageFile)
                .sorted(Comparator.comparing(path -> path.getFileName().toString()))
                .toList();

        if (imageFiles.isEmpty()) {
            throw new IOException("No image files found in input folder: " + imageDir);
        }

        Path firstImagePath = imageFiles.get(0);
        BufferedImage firstImage = ImageIO.read(firstImagePath.toFile());

        if (firstImage == null) {
            throw new IOException("Could not read image: " + firstImagePath);
        }

        int expectedWidth = firstImage.getWidth();
        int expectedHeight = firstImage.getHeight();

        System.out.println("Expected image dimension: "
                + expectedWidth + "x" + expectedHeight
                + " from " + firstImagePath.getFileName());

        for (Path imagePath : imageFiles) {
            BufferedImage image = ImageIO.read(imagePath.toFile());

            if (image == null) {
                throw new IOException("Could not read image: " + imagePath);
            }

            int width = image.getWidth();
            int height = image.getHeight();

            if (width != expectedWidth || height != expectedHeight) {
                throw new IllegalStateException(
                        "Image dimensions mismatch. "
                                + "Expected " + expectedWidth + "x" + expectedHeight
                                + ", but got " + width + "x" + height
                                + " in file: " + imagePath.getFileName()
                );
            }
        }

        System.out.println("All input images have same dimension: "
                + expectedWidth + "x" + expectedHeight
                + ". Total images: " + imageFiles.size());
    }

    private boolean isImageFile(Path path) {
        String name = path.getFileName().toString().toLowerCase(Locale.ROOT);

        return name.endsWith(".jpg")
                || name.endsWith(".jpeg")
                || name.endsWith(".png")
                || name.endsWith(".bmp")
                || name.endsWith(".tif")
                || name.endsWith(".tiff")
                || name.endsWith(".webp");
    }


    private void normalizeInputImagesToSameSize(Path inputDir) throws IOException {


        Path outputDir = Path.of("src", "main", "resources", "input_normalized")
                .toAbsolutePath()
                .normalize();

        int targetWidth = 4032;
        int targetHeight = 3024;

        Files.createDirectories(outputDir);

        var imageFiles = Files.list(inputDir)
                .filter(Files::isRegularFile)
                .filter(this::isImageFile)
                .sorted(Comparator.comparing(path -> path.getFileName().toString()))
                .toList();

        if (imageFiles.isEmpty()) {
            throw new IOException("No image files found in: " + inputDir);
        }

        for (Path imagePath : imageFiles) {
            BufferedImage source = ImageIO.read(imagePath.toFile());

            if (source == null) {
                throw new IOException("Could not read image: " + imagePath);
            }

            BufferedImage resized = resizeImage(source, targetWidth, targetHeight);

            String originalName = imagePath.getFileName().toString();
            String outputName = replaceExtensionWithJpg(originalName);

            Path outputPath = outputDir.resolve(outputName);

            ImageIO.write(resized, "jpg", outputPath.toFile());

            System.out.println("Normalized: "
                    + imagePath.getFileName()
                    + " "
                    + source.getWidth() + "x" + source.getHeight()
                    + " -> "
                    + targetWidth + "x" + targetHeight);
        }

        System.out.println("Normalized images saved to: " + outputDir);
    }

    private BufferedImage resizeImage(BufferedImage source, int targetWidth, int targetHeight) {
        BufferedImage output = new BufferedImage(
                targetWidth,
                targetHeight,
                BufferedImage.TYPE_INT_RGB
        );

        Graphics2D g = output.createGraphics();

        g.setRenderingHint(RenderingHints.KEY_INTERPOLATION, RenderingHints.VALUE_INTERPOLATION_BICUBIC);
        g.setRenderingHint(RenderingHints.KEY_RENDERING, RenderingHints.VALUE_RENDER_QUALITY);
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        g.drawImage(source, 0, 0, targetWidth, targetHeight, null);
        g.dispose();

        return output;
    }

    private String replaceExtensionWithJpg(String fileName) {
        int dot = fileName.lastIndexOf('.');
        if (dot == -1) {
            return fileName + ".jpg";
        }
        return fileName.substring(0, dot) + ".jpg";
    }

}