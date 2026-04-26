package photogrammetry.video;

import photogrammetry.process.CommandRunner;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

public class FFmpegFrameExtractor {

    private final String ffmpegPath;

    public FFmpegFrameExtractor(String ffmpegPath) {
        this.ffmpegPath = ffmpegPath;
    }

    public void extractFrames(Path videoPath, Path outputDir, double fps) throws IOException, InterruptedException {
        Files.createDirectories(outputDir);

        String outputPattern = outputDir.resolve("frame_%06d.png").toString();

        List<String> cmd = List.of(
                ffmpegPath,
                "-i", videoPath.toString(),
                "-vf", "fps=" + fps,
                "-q:v", "2",
                outputPattern
        );

        CommandRunner.run(cmd, new File("."));
    }
}
