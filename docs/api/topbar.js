/*
 * unimux 顶栏增强。渐进式:文件缺失或执行失败时页面仍按 doxygen 原生行为工作。
 * 不覆盖 doxygen 自带脚本的任何函数,只读取 DOM 做两件事:
 *   1) 仓库链接:CMake 生成的 unimux-repo-url.js 里带 window.UNIMUX_DOC_REPO_URL,留空则不显示;
 *   2) 当前模块高亮:先按页面文件名精确匹配(首页与六个模块页);
 *      匹配不到时(类页、命名空间页、文件页)退回 #nav-path 面包屑,取根节点之后第一个
 *      与模块同名的层级,把顶栏里对应模块标成当前项。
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

  function fileNameOf(href) {
    return href.substring(href.lastIndexOf('/') + 1).split('#')[0].split('?')[0];
  }

  function activate(link) {
    link.classList.add('ux-nav-link-active');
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
    var links = document.querySelectorAll('.ux-nav-link');
    if (!links.length) {
      return;
    }

    var i;
    var matched = false;
    for (i = 0; i < links.length; i++) {
      var href = links[i].getAttribute('href') || '';
      if (page && fileNameOf(href) === page) {
        activate(links[i]);
        matched = true;
      }
    }
    if (matched) {
      return;
    }

    // 面包屑形如 unimux > algorithm > OnlinePlanner:跳过项目根,取第一个与模块同名的层级。
    var crumbs = document.querySelectorAll('#nav-path a');
    for (i = 0; i < crumbs.length && !matched; i++) {
      var text = (crumbs[i].textContent || '').trim().toLowerCase();
      if (!text || text === 'unimux') {
        continue;
      }
      for (var j = 0; j < links.length; j++) {
        if ((links[j].textContent || '').trim().toLowerCase() === text) {
          activate(links[j]);
          matched = true;
          break;
        }
      }
    }
  });
})();
