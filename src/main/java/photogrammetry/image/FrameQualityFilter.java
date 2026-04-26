package photogrammetry.image;

import nu.pattern.OpenCV;
import org.opencv.core.*;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

import java.io.IOException;
import java.nio.file.*;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.stream.Collectors;

public class FrameQualityFilter {

    public void filterFrames(Path inputDir,
                             Path outputDir,
                             double blurThreshold,
                             double duplicateThreshold) throws IOException {
        Files.createDirectories(outputDir);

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
                System.out.println("blurScore: "+ blurScore + " |  " + blurThreshold);
                System.out.println("Excluded blur" + imagePath.toString() );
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
            } else{
                System.out.println("Excluded duplicate" + imagePath.toString() );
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

    public static void loadOpenCv(String absoluteDllDir) {
        OpenCV.loadLocally();

    }
}