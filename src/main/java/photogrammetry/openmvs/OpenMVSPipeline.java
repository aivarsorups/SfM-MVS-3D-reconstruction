package photogrammetry.openmvs;

import photogrammetry.config.PipelineConfig;
import photogrammetry.process.CommandRunner;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

public class OpenMVSPipeline {

    private final PipelineConfig cfg;

    public OpenMVSPipeline(PipelineConfig cfg) {
        this.cfg = cfg;
    }

    public void runAll() throws IOException, InterruptedException {
        Files.createDirectories(cfg.openMvsDir);

        interfaceColmap();
        try{
        densifyPointCloud();}
        catch (Exception e) {
            System.out.println(e);
            System.err.println("Could not to create dense point cloud");
        }
    }

    private void interfaceColmap() throws IOException, InterruptedException {
        System.out.println("interfaceColmap run");

        Path denseDir = cfg.denseDir.toAbsolutePath().normalize();
        Path openMvsDir = cfg.openMvsDir.toAbsolutePath().normalize();
        Path sceneMvs = openMvsDir.resolve("scene.mvs").toAbsolutePath().normalize();
        Path imageFolder = denseDir.resolve("images").toAbsolutePath().normalize();

        List<String> cmd = List.of(
                exe("InterfaceCOLMAP"),
                "-i", denseDir.toString(),
                "-o", sceneMvs.toString(),
                "--image-folder", imageFolder.toString()
        );

        CommandRunner.run(cmd, openMvsDir.toFile());
    }

    private void densifyPointCloud() throws IOException, InterruptedException {
        System.out.println("densifyPointCloud run");

        Path openMvsDir = cfg.openMvsDir.toAbsolutePath().normalize();
        Path sceneMvs = openMvsDir.resolve("scene.mvs").toAbsolutePath().normalize();
        Path sceneDenseMvs = openMvsDir.resolve("scene_dense.mvs").toAbsolutePath().normalize();

        if (!Files.exists(sceneMvs)) {
            throw new IllegalStateException("scene.mvs not found: " + sceneMvs);
        }

        List<String> cmd = List.of(
                exe("DensifyPointCloud"),
                "--input-file", sceneMvs.toString(),
                "--working-folder", openMvsDir.toString(),
                "--output-file", sceneDenseMvs.toString(),
                "--archive-type", "-1",
                "--resolution-level", "2"
        );

        CommandRunner.run(cmd, openMvsDir.toFile());

        if (!Files.exists(sceneDenseMvs)) {
            throw new IllegalStateException("scene_dense.mvs was not created: " + sceneDenseMvs);
        }
    }

    private String exe(String name) {
        if (cfg.openMvsBinDir == null) {
            throw new IllegalStateException("openMvsBinDir is not set");
        }
        Path exePath = cfg.openMvsBinDir.resolve(name + ".exe");
        if (!Files.exists(exePath)) {
            throw new IllegalStateException("OpenMVS executable not found: " + exePath);
        }
        return exePath.toString();
    }
}