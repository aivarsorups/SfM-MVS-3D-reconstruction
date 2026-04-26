package photogrammetry;

import photogrammetry.colmap.ColmapPipeline;
import photogrammetry.config.PipelineConfig;
import photogrammetry.image.FrameQualityFilter;
import photogrammetry.openmvs.OpenMVSPipeline;
import photogrammetry.video.FFmpegFrameExtractor;

import java.nio.file.Path;
import java.util.List;

public class Main {

    private static final boolean RUN_EXTRACTION = false;
    private static final boolean RUN_FILTERING = false;
    private static final boolean RUN_COLMAP = true;
    private static final boolean RUN_MVS = true;


    public static void main(String[] args) {
        try {
            FrameQualityFilter.loadOpenCv("C:\\opencv\\build\\java\\x64\\opencv_java490.dll");

            //Path videoPath = Path.of( "C:\\SVN\\Project\\src\\main\\resources\\mag_test_video\\test15.mp4");
            Path videoPath = Path.of("C:\\SVN\\Project\\src\\main\\resources\\mag_test_video\\composition.mov");

            Path workspace = Path.of("C:\\SVN\\Project\\src\\main\\resources\\reconstruction_workspace");

            PipelineConfig cfg = PipelineConfig.createDefault(videoPath, workspace);

            cfg.ffmpegPath = "C:\\SVN\\ffmpeg-master-latest-win64-gpl-shared\\bin\\ffmpeg.exe";
            cfg.colmapPath = "C:\\Users\\aivar\\Downloads\\colmap-x64-windows-cuda\\COLMAP.bat";
            cfg.openMvsBinDir = Path.of("C:\\vc17\\x64\\Release");

            cfg.targetFps = 3.0;
            cfg.blurThreshold = 10.0;
            cfg.duplicateThreshold = 3.0;
            cfg.maxImageSize = 2000;
            cfg.cameraModel = "SIMPLE_RADIAL";
            cfg.useGpu = true;

            if (RUN_EXTRACTION) {
                System.out.println("=== STEP 1: Extract frames ===");
                FFmpegFrameExtractor extractor = new FFmpegFrameExtractor(cfg.ffmpegPath);
                extractor.extractFrames(cfg.videoPath, cfg.rawFramesDir, cfg.targetFps);
            }

            if (RUN_FILTERING) {
                System.out.println("=== STEP 2: Filter frames ===");
                FrameQualityFilter filter = new FrameQualityFilter();
                filter.filterFrames(
                        cfg.rawFramesDir,
                        cfg.filteredFramesDir,
                        cfg.blurThreshold,
                        cfg.duplicateThreshold
                );
            }

            if (RUN_COLMAP) {
                System.out.println("=== STEP 3: Run COLMAP pipeline ===");
                ColmapPipeline colmapPipeline = new ColmapPipeline(cfg);
                colmapPipeline.runAll();
            }
            System.out.println("=== DONE ===");
            System.out.println("Filtered frames: " + cfg.filteredFramesDir);
            System.out.println("Dense model: " + cfg.denseDir);
            //System.out.println("Mesh: " + cfg.meshDir.resolve("meshed-poisson.ply"));
            System.out.println("Textured mesh dir: " + cfg.meshDir.resolve("textured"));

            if (RUN_MVS) {
                OpenMVSPipeline openMVSPipeline = new OpenMVSPipeline(cfg);
                openMVSPipeline.runAll();
                System.out.println("=== DONE ===");
                System.out.println("Base COLMAP mesh: " + cfg.meshDir.resolve("meshed-poisson.ply"));
                System.out.println("Improved OpenMVS OBJ: " + cfg.openMvsDir.resolve("model_refined.obj"));
                System.out.println("Improved textured mesh folder: " + cfg.openMvsDir);
            }

            List<String> cmd = List.of(
                    "python",
                    "C:\\SVN\\Project\\scripts\\poisson_reconstruct.py"
            );

            ProcessBuilder pb = new ProcessBuilder(cmd);
            pb.inheritIO();
            Process p = pb.start();
            int code = p.waitFor();

            if (code != 0) {
                throw new RuntimeException("PyMeshLab script failed, exit code: " + code);
            }
        } catch (Exception e) {
            e.printStackTrace();
        }
    }
}