pipeline {
  agent {
    dockerfile {
      dir 'ci'
      args '-v /data/kitti:/data/kitti:ro'
    }
  }
  parameters {
    booleanParam(name: 'REAL_KITTI', defaultValue: false,
                 description: 'Also verify KITTI drive 0001 from /data/kitti')
  }
  options {
    timestamps()
    timeout(time: 60, unit: 'MINUTES')
    buildDiscarder(logRotator(numToKeepStr: '20'))
  }
  environment {
    REPORTS = "${WORKSPACE}/build/reports/${BUILD_NUMBER}"
    TICKETS = "${WORKSPACE}/build/reports/tickets"
    RUN_LABEL = "${JOB_NAME} #${BUILD_NUMBER}"
  }
  stages {
    stage('Build and checks') {
      steps {
        script {
          withEnv(["KITTI_RAW_DIR=${params.REAL_KITTI ? '/data/kitti' : ''}"]) {
            sh 'bash scripts/ci.sh all'
          }
        }
      }
    }
  }
  post {
    always {
      junit allowEmptyResults: true,
            testResults: "build/reports/${env.BUILD_NUMBER}/ctest.xml, build/reports/${env.BUILD_NUMBER}/pytest.xml, build/reports/${env.BUILD_NUMBER}/rsverify-*/rsverify.junit.xml, tools/rs-triage/target/surefire-reports/*.xml"
      archiveArtifacts allowEmptyArchive: true,
                       artifacts: "build/reports/${env.BUILD_NUMBER}/**, build/reports/tickets/*.md"
    }
  }
}
