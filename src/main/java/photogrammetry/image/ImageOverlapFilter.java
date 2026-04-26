package photogrammetry.image;


import nu.pattern.OpenCV;
import org.opencv.calib3d.Calib3d;
import org.opencv.core.*;
import org.opencv.features2d.BFMatcher;
import org.opencv.features2d.ORB;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.IOException;
import java.nio.file.*;
import java.util.*;
import java.util.stream.Collectors;

public class ImageOverlapFilter {

    private final double overlapThreshold = 0.75; // например 0.75
    private final int maxFeatures;
    private final double ransacReprojThreshold;

    public ImageOverlapFilter(double overlapThreshold, int maxFeatures, double ransacReprojThreshold) {
        this.maxFeatures = maxFeatures;
        this.ransacReprojThreshold = ransacReprojThreshold;
    }

    public void filterByOverlap(Path inputDir, Path outputDir) throws IOException {
        Files.createDirectories(outputDir);

        List<Path> images = Files.list(inputDir)
                .filter(Files::isRegularFile)
                .filter(this::isImageFile)
                .sorted()
                .collect(Collectors.toList());

        if (images.isEmpty()) {
            System.out.println("Нет изображений в папке: " + inputDir);
            return;
        }

        Path prevKept = images.get(0);
        copyFile(prevKept, outputDir.resolve(prevKept.getFileName()));
        System.out.println("KEEP first: " + prevKept.getFileName());

        for (int i = 1; i < images.size(); i++) {
            Path current = images.get(i);

            double overlap = estimateOverlap(prevKept.toString(), current.toString());
            System.out.printf(Locale.US,
                    "Compare %s vs %s -> overlap = %.2f%%%n",
                    prevKept.getFileName(),
                    current.getFileName(),
                    overlap * 100.0
            );

            if (overlap > overlapThreshold) {
                copyFile(current, outputDir.resolve(current.getFileName()));
                prevKept = current;
                System.out.println("KEEP: " + current.getFileName());
            } else {
                System.out.println("SKIP: " + current.getFileName());
            }
        }
    }

    public double estimateOverlap(String imagePath1, String imagePath2) {
        Mat img1 = Imgcodecs.imread(imagePath1);
        Mat img2 = Imgcodecs.imread(imagePath2);

        if (img1.empty() || img2.empty()) {
            System.err.println("Не удалось прочитать изображения: " + imagePath1 + " / " + imagePath2);
            return 0.0;
        }

        Mat gray1 = new Mat();
        Mat gray2 = new Mat();
        Imgproc.cvtColor(img1, gray1, Imgproc.COLOR_BGR2GRAY);
        Imgproc.cvtColor(img2, gray2, Imgproc.COLOR_BGR2GRAY);

        ORB orb = ORB.create(maxFeatures);

        MatOfKeyPoint kp1 = new MatOfKeyPoint();
        MatOfKeyPoint kp2 = new MatOfKeyPoint();
        Mat desc1 = new Mat();
        Mat desc2 = new Mat();

        orb.detectAndCompute(gray1, new Mat(), kp1, desc1);
        orb.detectAndCompute(gray2, new Mat(), kp2, desc2);

        if (desc1.empty() || desc2.empty()) {
            return 0.0;
        }

        BFMatcher matcher = BFMatcher.create(org.opencv.core.Core.NORM_HAMMING, false);

        List<MatOfDMatch> knnMatches = new ArrayList<>();
        matcher.knnMatch(desc1, desc2, knnMatches, 2);

        List<DMatch> goodMatches = new ArrayList<>();
        for (MatOfDMatch mat : knnMatches) {
            DMatch[] matches = mat.toArray();
            if (matches.length >= 2) {
                if (matches[0].distance < 0.75 * matches[1].distance) {
                    goodMatches.add(matches[0]);
                }
            }
        }

        if (goodMatches.size() < 10) {
            return 0.0;
        }

        List<KeyPoint> keypoints1 = kp1.toList();
        List<KeyPoint> keypoints2 = kp2.toList();

        List<Point> pts1 = new ArrayList<>();
        List<Point> pts2 = new ArrayList<>();

        for (DMatch match : goodMatches) {
            pts1.add(keypoints1.get(match.queryIdx).pt);
            pts2.add(keypoints2.get(match.trainIdx).pt);
        }

        MatOfPoint2f src = new MatOfPoint2f();
        src.fromList(pts2); // текущее изображение -> предыдущее

        MatOfPoint2f dst = new MatOfPoint2f();
        dst.fromList(pts1);

        Mat inlierMask = new Mat();
        Mat H = Calib3d.findHomography(src, dst, Calib3d.RANSAC, ransacReprojThreshold, inlierMask);

        if (H.empty()) {
            return 0.0;
        }

        double inlierRatio = computeInlierRatio(inlierMask);
        if (inlierRatio < 0.3) {
            return 0.0;
        }

        return computeProjectedOverlap(img1.size(), img2.size(), H);
    }

    private double computeInlierRatio(Mat inlierMask) {
        if (inlierMask.empty()) {
            return 0.0;
        }

        int inliers = 0;
        for (int i = 0; i < inlierMask.rows(); i++) {
            double[] v = inlierMask.get(i, 0);
            if (v != null && v.length > 0 && v[0] > 0) {
                inliers++;
            }
        }
        return inliers / (double) inlierMask.rows();
    }

    private double computeProjectedOverlap(Size prevSize, Size currSize, Mat homographyCurrToPrev) {
        MatOfPoint2f currCorners = new MatOfPoint2f(
                new Point(0, 0),
                new Point(currSize.width - 1, 0),
                new Point(currSize.width - 1, currSize.height - 1),
                new Point(0, currSize.height - 1)
        );

        MatOfPoint2f projectedCorners = new MatOfPoint2f();
        Core.perspectiveTransform(currCorners, projectedCorners, homographyCurrToPrev);

        Point[] projected = projectedCorners.toArray();
        if (projected.length != 4) {
            return 0.0;
        }

        Rect prevRect = new Rect(0, 0, (int) prevSize.width, (int) prevSize.height);

        double minX = Arrays.stream(projected).mapToDouble(p -> p.x).min().orElse(0);
        double minY = Arrays.stream(projected).mapToDouble(p -> p.y).min().orElse(0);
        double maxX = Arrays.stream(projected).mapToDouble(p -> p.x).max().orElse(0);
        double maxY = Arrays.stream(projected).mapToDouble(p -> p.y).max().orElse(0);

        Rect projectedRect = new Rect(
                (int) Math.floor(minX),
                (int) Math.floor(minY),
                (int) Math.ceil(maxX - minX),
                (int) Math.ceil(maxY - minY)
        );

        Rect intersection = intersect(prevRect, projectedRect);
        if (intersection.width <= 0 || intersection.height <= 0) {
            return 0.0;
        }

        double intersectionArea = (double) intersection.width * intersection.height;
        double currentArea = currSize.width * currSize.height;

        double overlap = intersectionArea / currentArea;
        return Math.max(0.0, Math.min(1.0, overlap));
    }

    private Rect intersect(Rect a, Rect b) {
        int x1 = Math.max(a.x, b.x);
        int y1 = Math.max(a.y, b.y);
        int x2 = Math.min(a.x + a.width, b.x + b.width);
        int y2 = Math.min(a.y + a.height, b.y + b.height);

        int w = x2 - x1;
        int h = y2 - y1;

        if (w <= 0 || h <= 0) {
            return new Rect(0, 0, 0, 0);
        }

        return new Rect(x1, y1, w, h);
    }

    private boolean isImageFile(Path path) {
        String name = path.getFileName().toString().toLowerCase(Locale.ROOT);
        return name.endsWith(".jpg")
                || name.endsWith(".jpeg")
                || name.endsWith(".png")
                || name.endsWith(".bmp")
                || name.endsWith(".tif")
                || name.endsWith(".tiff");
    }

    private void copyFile(Path src, Path dst) throws IOException {
        Files.copy(src, dst, StandardCopyOption.REPLACE_EXISTING);
    }

    public static void main(String[] args) {
        OpenCV.loadLocally();

        try {
            Path inputDir = Path.of("C:\\SVN\\Project\\src\\main\\resources\\reconstruction_workspace\\frames_filtered");
            Path outputDir = Path.of("C:\\SVN\\Project\\src\\main\\resources\\reconstruction_workspace\\frames_filtered\\frames_overlap_filtered");

            ImageOverlapFilter filter = new ImageOverlapFilter(
                    0.75,  // overlap >= 75% => пропустить
                    3000,  // max ORB features
                    3.0    // RANSAC threshold
            );

            filter.filterByOverlap(inputDir, outputDir);
            System.out.println("Готово. Результат: " + outputDir);

        } catch (Exception e) {
            e.printStackTrace();
        }
    }
}
