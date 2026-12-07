/*
 * unimux 顶栏增强。渐进式:文件缺失或执行失败时页面仍按 doxygen 原生行为工作。
 * 不覆盖 doxygen 自带脚本的任何函数,只读取 DOM 做两件事:
 *   1) 仓库链接:CMake 生成的 unimux-repo-url.js 里带 window.UNIMUX_DOC_REPO_URL,留空则不显示;
 *   2) 当前模块高亮:按当前页面文件名给 .ux-nav-link 加 ux-nav-link-active。
 */
(function () {
  'use strict';

  function onReady(fn) {
    if (document.readyState === 'loading') {
      document.addEventListener('DOMContentLoaded', fn);
    } else {
      fn();
    }
  }

  function currentPage() {
    var path = window.location.pathname || '';
    var name = path.substring(path.lastIndexOf('/') + 1);
    return name.split('#')[0].split('?')[0];
  }

  onReady(function () {
    var repoUrl = (window.UNIMUX_DOC_REPO_URL || '').trim();
    var repoLink = document.getElementById('ux-repo-link');
    if (repoLink) {
      if (repoUrl) {
        repoLink.setAttribute('href', repoUrl);
        repoLink.classList.add('ux-repo-visible');
      } else if (repoLink.parentNode) {
        repoLink.parentNode.removeChild(repoLink);
      }
    }

    var page = currentPage();
    if (!page) {
      return;
    }
    var links = document.querySelectorAll('.ux-nav-link');
    for (var i = 0; i < links.length; i++) {
      var href = links[i].getAttribute('href') || '';
      var target = href.substring(href.lastIndexOf('/') + 1).split('#')[0];
      if (target && target === page) {
        links[i].classList.add('ux-nav-link-active');
      }
    }
  });
})();
